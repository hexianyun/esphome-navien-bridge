#!/usr/bin/env python3
"""Startup-safety static checks (regression for the missing-braces bug
where setup() requested insertion unconditionally)."""
import re, sys
cpp = open('components/navien_bus/navien_bus.cpp').read()
yaml = open('navien.yaml').read()
init = open('components/navien_bus/__init__.py').read()
fails = []
# request_insert in setup must be inside a braced if(auto_insert_) block
m = re.search(r'if \(auto_insert_\) \{([^}]*)\}', cpp, re.S)
if not m or 'request_insert' not in m.group(1):
    fails.append('setup request_insert not inside braced if(auto_insert_)')
if re.search(r'if \(auto_insert_\)\s*\n\s+ch_', cpp):
    fails.append('unbraced if(auto_insert_) pattern present')
# defaults: bypass at boot
if 'auto_insert: false' not in yaml:
    fails.append('yaml auto_insert not false')
if 'default=False' not in init:
    fails.append('component auto_insert default not False')
for kind in ('override', 'inserted'):
    blk = re.search(r'kind: %s.*?restore_mode: (\w+)' % kind, yaml, re.S)
    if not blk or blk.group(1) != 'ALWAYS_OFF':
        fails.append(f'{kind} switch not ALWAYS_OFF')
# relay GPIOs driven low in setup before apply_machine_
setup = cpp[cpp.index('void NavienBus::setup()'):cpp.index('void NavienBus::dump_config()')]
if 'gpio_set_level(relay_gpios[i], 0)' not in setup:
    fails.append('relay GPIOs not initialised low in setup')
print('FAIL:', fails) if fails else print('startup checks passed')
sys.exit(1 if fails else 0)
