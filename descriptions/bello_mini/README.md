# Bello Mini

Humanoid with a two-axis waist and two motor-driven cranks and rods on each ankle. The upper and lower cranks move the foot in pitch and roll. The URDF records the shaft axes, ball centers, rod lengths and component inertias at the CAD assembly pose. The right crank and rod placements are inferred from the left assembly.

![Bello Mini exterior from two angles](images/bello_mini.png)

[URDF](urdf/bello_mini.urdf) · [Hardware inventory](hardware.yaml) · [Stereo lens detail](images/stereo-lenses.png)

**Collision geometry and joint axes**

![Bello Mini collision shapes and movable joint axes from the same two angles](images/bello_mini-collision.png)

See the [motor topology and calibration notes](motor_topology.yaml) before using the hardware profile.

The native simulation uses the RS02's nominal low-speed output inertia of 0.0042 kg·m² per ankle shaft. The comparison profile uses 0.02 kg·m² to evaluate the provisional installed-drive estimate. Both values refer to the crank shaft after reduction. Hardware calibration will establish the installed value. [RobStride RS series specification, page 11](https://github.com/RobStride/Product_Information/blob/9dcbce6df00bfe5a887fd6839ec1f64b2a230778/%E7%81%B5%E8%B6%B3%E6%97%B6%E4%BB%A3RS%E7%B3%BB%E5%88%97%E4%BA%A7%E5%93%81%E8%A7%84%E6%A0%BC%E4%BB%8B%E7%BB%8D%282026.010.09%29.pdf)
