Read `PLAN.md` first: the goal, the rules for changing this code (section 1), how to build and test (section 6), the milestones (section 7) and the known traps (section 8).

Before and after every change:

    make -j4 && make -j4 -O check && make -j4 -O acceptance

`acceptance` needs ROS 2 Jazzy and `ros_ws/install` sourced. If you cannot run it, say so.
