# RK1 compact pod: mechanical design

Status: concept. Nothing here has been built or tested.

One housing holds the computer, all sensors and the antennas. Two rails stay on the crossbars. The pod hooks in at the front and locks with two levers at the back. One cable goes to the car.

![Front](../renders/concept/pod-front.jpg)
![Rear](../renders/concept/pod-rear.jpg)

| Item | Value | Basis |
|---|---|---|
| Body length x width | 420 x 400 mm | CAD |
| Height above the crossbar, with lidar | 263 mm | CAD |
| Mass of the pod | about 13.4 kg | CAD volume times density, part masses partly estimated |
| Mass of the two rails | about 2 kg | CAD |
| Sensors | 1 lidar, 5 radars, 6 cameras, 2 antennas | [pod.py](pod/pod.py) |

The first enclosure concept (1080 x 1120 mm) was dropped. The files in [cad](cad) that remain are shared helpers: board and sensor models, export and shape tools. The [specification](../spec/spec.yaml) and the documents still describe the first concept and will be updated to the pod.

Build the model:

```bash
cd pod && python pod.py /tmp/pod.glb
```
