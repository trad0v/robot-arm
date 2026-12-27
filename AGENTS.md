Read `PLAN.md` first: the goal, the rules for changing this code (section 1), how to build and test (section 6), the milestones (section 7) and the known traps (section 8). `docs/design.md` describes the target design: mechanics, wrist sensing and the Linux companion. Where it disagrees with a future milestone, it decides.

Before and after every change:

    make -j4 && make -j4 -O check && make -j4 -O acceptance

`acceptance` needs ROS 2 Jazzy and `ros_ws/install` sourced. If you cannot run it, say so.
