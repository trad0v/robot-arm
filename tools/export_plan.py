#!/usr/bin/env python3
"""Write arm-os-plan.md: PLAN.md followed by every source file, so that the whole project travels as one Markdown file."""
import os
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
FILES = '''
.gitattributes AGENTS.md core/rt.h core/rt.c arm/arm.h arm/arm.c ros/pick_action.h ros/pick_action.c app/main.c
port/port.h port/port.c port/zenoh_generic_platform.h port/make_config.py
.github/workflows/ci.yml
boards/board.h boards/startup.h boards/semihosting.h boards/sections.ld boards/mps2/board.c boards/mps2/f103c8.ld boards/mps2/f103cb.ld boards/mps2/h503.ld boards/stm32f405/overrun.c
boards/stm32f405/board.c boards/stm32f405/f405.ld boards/pc/board.c
test/sim.c test/trace.c test/arm_test.c test/action_test.c test/frame_test.c test/stress.c test/fasttick.c test/speed.c test/cable.py test/rig.py test/acceptance.py
ros_ws/src/arm_msgs/action/Pick.action ros_ws/src/arm_msgs/action/PickObject.action ros_ws/src/arm_msgs/srv/CanPick.srv ros_ws/src/arm_msgs/CMakeLists.txt ros_ws/src/arm_msgs/package.xml
third_party/fetch.sh third_party/changes.patch third_party/BUILD.bazel third_party/pico_ros.BUILD
Makefile MODULE.bazel BUILD.bazel platforms/BUILD.bazel .bazelrc .bazelversion tools/export_plan.py docs/design.md
'''.split()
LANGUAGE = {'.c': 'c', '.h': 'c', '.py': 'python', '.sh': 'bash', '.patch': 'diff', '.xml': 'xml', '.md': 'markdown', '.bazel': 'python', '.BUILD': 'python'}
FENCE = '`' * 4
out = [open(f'{ROOT}/PLAN.md', encoding='utf-8').read().rstrip(), '\n\n# Appendix: all source files\n\nSection 1 has a command that unpacks them.\n']
for f in FILES:
    text = open(f'{ROOT}/{f}', encoding='utf-8').read()
    assert FENCE not in text and text.endswith('\n'), f
    out.append(f'\n### `{f}`\n\n{FENCE}{LANGUAGE.get(os.path.splitext(f)[1], "text")}\n{text}{FENCE}\n')
open(f'{ROOT}/arm-os-plan.md', 'w', encoding='utf-8').write(''.join(out))

skip = {'.git', 'build', 'pico-ros', '__pycache__', 'install', 'log', 'zenoh-pico'}
found = [os.path.relpath(os.path.join(d, n), ROOT) for d, dirs, names in os.walk(ROOT) if not dirs.__setitem__(slice(None), [x for x in dirs if x not in skip and not x.startswith('bazel-')]) for n in names]
print(f'arm-os-plan.md: {len(FILES)} files, {sum(map(len, out)) // 1000} KB. Left out: ' + ' '.join(sorted(set(found) - set(FILES) - {'PLAN.md', 'arm-os-plan.md', 'port/zenoh_generic_config.h'})))
