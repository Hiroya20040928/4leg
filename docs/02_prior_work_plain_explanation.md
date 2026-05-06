# 02 Prior Work Plain Explanation

This project combines several known ideas in a specific way.

Capturability asks whether the robot can recover without falling after a disturbance. For quadrupeds this depends on full body state, contacts, actuator limits, and terrain. This project does not claim to solve full capturability. It projects the problem into a smaller online state so the controller can use a practical margin.

Push recovery studies how a legged robot responds to external pushes. Prior work already considers foot placement, timing, and force redistribution. This project focuses on when to apply left-right asymmetry during symmetric trot, rather than applying asymmetric behavior all the time.

Left-right asymmetry can reduce roll motion, but always applying asymmetry may introduce yaw drift, lateral deviation, and unnecessary energy cost. The proposed mechanism is sparse: use asymmetry near a phase- and roll-aware risk boundary, then return to symmetric trot when the robust margin is safe.

