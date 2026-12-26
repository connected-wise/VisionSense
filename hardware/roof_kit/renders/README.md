# Pictures of the pod

Rendered from the CAD model in [mechanical/pod](../mechanical/pod/pod.py), not photographs. Nobody has built the pod yet.

| Picture | Shows |
|---|---|
| ![](pod-front.jpg) | **Front.** Two cameras, front radar, dome with the intake below its edge, lidar on top. The car connector is on the right side |
| ![](pod-rear.jpg) | **Rear.** Fan grille between the rear cameras, the two levers, the catch in the middle |
| ![](pod-side.jpg) | **Side.** Pod on its rails. Top of the lidar 296 mm above the crossbars |
| ![](pod-top.jpg) | **Top.** 420 x 400 mm with the corners cut off |
| ![](pod-open.jpg) | **Open.** Dome and lid taken off: computer board in the middle, camera boards beside it, network board and supply below |
| ![](pod-exploded.jpg) | **Pulled apart.** From below: housing, boards, lid with fins, antennas and position board, dome, lidar. Some cables, pads and screws are left out |
| ![](pod-on-roof.jpg) | **On the roof.** Hooks at the front, levers at the rear, one cable |
| ![](car-front.jpg) | **On a car, front** |
| ![](car-rear.jpg) | **On a car, rear** |

What the pictures simplify:

- Screw threads, wires inside the housing and the marks on the sheets are not drawn.
- Sensors are simple shapes in the size of the data sheets.
- The car is a made up shape in the size of a mid-size SUV.

## Make them again

```bash
python ../mechanical/pod/pod.py pod.glb
python scripts/pod_scenes.py front pod.glb pod-front.png 64 1
```

Scenes: `front`, `rear`, `side`, `top`, `open`, `exploded`, `car_close`, `car`, `car_rear`. The two numbers are samples and scale. The scripts need Blender as a Python module (`bpy`). One picture takes 5 to 15 minutes on four cores.

The car scenes take the wheels from the model below. Give its path in the environment variable `CAR_CONCEPT`. Without it the scripts draw plain wheels.

## Licence of the wheels

[Car Concept](https://github.com/KhronosGroup/glTF-Sample-Assets/tree/main/Models/CarConcept), (c) 2024 Darmstadt Graphics Group GmbH, model and textures by Eric Chadwick, [CC BY 4.0](https://creativecommons.org/licenses/by/4.0/), from the glTF Sample Assets. Colours were changed, only the wheels are used.

The body of the car is our own geometry.
