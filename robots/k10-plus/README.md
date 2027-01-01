# SwitchBot K10+

[`robot.sdf`](robot.sdf) describes the K10+ for the simulator. [Its physics page](physics.md) says how the figures are obtained and what each rests on, so that any owner can repeat the measurements on their own robot and improve them. The purpose is interoperability: running the robot's own software, and other software, against a faithful model of the body. What the simulated robot does differently is in the [known limits](../../docs/known-limits.md#switchbot-k10).

The drawing of the robot in the apps (`robot/`) is an original parametric model made for this project, Apache-2.0, shaped by [the measured figures](physics.md#figures) and a phone scan of a K10+; no photograph or scan is part of it. The dust bin, and the mop cloth with its plate, are drawn while they are on the robot; under the cloth the main brush is drawn still. The drawing of the station (`dock/`) is estimated from published pictures and manuals, not measured.

## The station

[`dock.sdf`](dock.sdf) is the K10+'s own station: it stands wherever a scene stands one, and a session starts with the robot backed onto it. While the robot's contacts press the station's, its charger sees a 24 V supply: it says so on a pin and on an analog input, and charges the pack while the software enables it, at a constant current and then, with the pack's terminals held at 16.8 V, at a falling one, as the MP2659 on the board does; the pack is full at 16.48 V.

Four infrared emitters in the station send their codes at the same time, and the robot steers by which of them each of its receivers sees. Placed in each of the seven zones in front of the station, the original kernel in the simulator reads the codes expected there, on all three receivers. The receivers' middles are 50 mm above the floor (measured by hand on a K10+, about 2 mm either way); the directions and apertures of emitters and receivers are estimates. The original software drives back to the station, finds its infrared and, with its scanner, its round bay, and turns round in front of it, but does not yet [seat itself on it](../../docs/known-limits.md#switchbot-k10).

The robot backs into a round bay under the tower. Its wall is what the scanner sees of the station: the simulated station has it as flat pieces along the curve of the drawing. Without it, with a flat wall there, the original software did not turn round at all. In the middle of the bay, below the scanner's height, is the mouth through which the station empties the dust bin: the robot's rear comes to rest on it with its bars on the springs. Its place and size are the drawing's; its seal, which gives, is taken as rigid.

The robot backs onto its station: its two charging bars are on its rear face, about 33 degrees to each side of straight back, 135 mm apart, as a phone scan puts them. Of the three infrared receivers its kernel knows, two are taken to look forward through the front window and the third about 66 degrees right of forward, through the dark slot on that side of the bumper: an assumption, as nobody has traced the wires. That slot also holds an infrared emitter, which is not modelled. The original software was not seen to take a distance from it: its converter inputs, its log and its bus show none, on the robot or here. That the third is the one on `GPIO2_B5` follows from the other two being at the front. Which of the front two is on `GPIO1_C2` (left of forward) and which on `GPIO1_C1` (right) follows from what the original software counts on each while it comes up to the station, against the kernel's own names for the two pins; neither was traced on a board. The apps and the library call it `top`, the name of the third receiver on robots that have it there.

Every figure of the station and of the charger is an estimate: the station's shape and contact places, its supply's current, the charge current and the divider in front of the station's voltage. None was measured on a station: the recordings of a K10+ were made away from it.

## In an app

Choose **SwitchBot K10+** in the session settings. Its one processor, the RK3308, takes a firmware library, such as the [sweep example](../../examples/sweep/), or your robot's flash image. The desktop app runs the flash image virtualised on a Mac with Apple silicon and emulated, several times slower, elsewhere (**CPU engine**). All three apps run firmware libraries.

The flash image is a file of 276,824,064 bytes: the pages of the 256 MiB NAND chip in order, each with its spare bytes. A dump from a chip reader is laid out differently. Make the file from a logical image with `nand-image`:

```sh
cargo run --release -p sweepersim-rockchip-nand --bin nand-image -- LOGICAL-IMAGE NEW-RAW-IMAGE
```

The robot probably changes the file while it runs: choose a copy, and keep the original. Choose **Emulated, from a flash image**, pick the file, start the session and press **A · Start / Clean**. The panel has two keys, start and home. The image holds what is personal to your robot and home; so do the run's recordings.

From a terminal: `sweepersim run --robot switchbot_k10_plus --scene ROOM.json --flash COPY`. In a build from source, `sweepersim` runs the image through `sweepersim-hypervisor-worker` beside it, which you build and, on a Mac, sign yourself: [how](../../crates/hypervisor-worker/README.md#running-it).

## The link to the radio processor

The phone app talks to the robot's Bluetooth processor (RTL8762C), which hands what it is asked to the programs on the Linux processor over its `UART0` (`/dev/ttyS0`), 115200 baud, 8N1. The simulator does not emulate that processor and stands in for it on this port. It sends the two commands below when asked, nothing by itself, and shows each frame of the link in the MCU console.

| Command | Payload | Bluetooth command it ends |
| --- | --- | --- |
| `clean`, start cleaning, as the start button does | `04 ff ff 70 01` | `57 0f 5a 00 ff ff 70 01` |
| `dock`, return to the station | `04 ff ff 70 02` | `57 0f 5a 00 ff ff 70 02` |

A frame is `68 01`, the payload's length (16 bits, big endian, 1 to 4096), the payload, CRC-16/MODBUS over all before it (big endian) and `97`, which is counted but not checked. The robot answers a command with the payload `50`, and a frame with a bad checksum with `06`.

Source: watching the robot's running programs on this port in the simulator, and the public Bluetooth commands (pySwitchbot, protocol version 1). Nothing that belongs to pairing, accounts or encryption is part of it.

## Physics and figures

[physics.md](physics.md) has the layout, weight, springs, scanner optics and inertial sensor, what belongs to the model and what to the one measured robot, the [method](physics.md#method) and [every figure](physics.md#figures) with what it rests on.

## Keep private

No vendor code or text is in this repository, and no flash image. An image holds what is personal to its robot and home: keep yours to yourself.
