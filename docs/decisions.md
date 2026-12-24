# Key decisions

- **Robot and simulator:** UR5e with a Robotiq 2F-85, simulated in MuJoCo for its accurate contact. Robot models from MuJoCo Menagerie, unchanged.
- **Who moves the robot:** a deterministic task controller with motion planning, not a learned policy, so every move can be checked and explained.
- **Fixed rules decide:** the checks and recovery are fixed rules. The AI agent only advises; the camera and the AI can stop a step, never approve one.
- **Simulator truth only for scoring:** the controller and the checks never see the simulator's exact positions. They work from simulated sensors and cameras, as a real robot would.
- **Tests registered before they run:** each test's pass criteria were written down before its results were seen. Failed runs were kept, not replaced.
- **Grip on the cap:** every item is gripped by its cap, the same way for every size.
- **Speed matched to weight:** bottles are carried low and more gently than tubes.
- **Placed on marked spots:** holders can go on any marked spot within reach. A layout that the robot cannot work with is refused before the job starts.
