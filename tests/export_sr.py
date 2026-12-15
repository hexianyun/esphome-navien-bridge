"""Export an unfiltered, 1 MHz sigrok D0 trace as level/duration_us pairs."""
import argparse
import configparser
import re
import zipfile
from pathlib import Path

D0 = bytes(i & 1 for i in range(256))


def read_runs(path):
    with zipfile.ZipFile(path) as src:
        meta = configparser.ConfigParser()
        meta.read_string(src.read("metadata").decode())
        dev = meta["device 1"]
        if (dev["samplerate"], dev["unitsize"], dev["probe1"]) != ("1 MHz", "1", "D0"):
            raise ValueError("Expected 1 MHz, one byte per sample, D0 on bit zero")
        prefix = dev["capturefile"] + "-"
        chunks = sorted((int(n[len(prefix):]), n) for n in src.namelist()
                        if n.startswith(prefix))
        if not chunks or any(i != j for j, (i, _) in enumerate(chunks, 1)):
            raise ValueError("Missing or duplicate logic blocks")

        last = None
        duration = 0
        for _, name in chunks:
            data = src.read(name).translate(D0)
            for match in re.finditer(rb"\x00+|\x01+", data):
                level = data[match.start()]
                if level != last:
                    if duration:
                        yield last, duration
                    last, duration = level, 0
                duration += match.end() - match.start()
        if not duration:
            raise ValueError("No samples")
        yield last, duration


def export(path, output):
    runs = list(read_runs(path))
    header = f"# sigrok {path.name} D0 numeric order 1 MHz; raw level duration_us\n"
    output.write_bytes((header + "".join(f"{v} {d}\n" for v, d in runs)).encode())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    if args.source.resolve() == args.output.resolve():
        parser.error("Choose a different output file")
    export(args.source, args.output)
