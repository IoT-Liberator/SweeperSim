# SwitchBot K10+

[`robot.sdf`](robot.sdf) describes the K10+ for the simulator. This page says how its figures are obtained and what each rests on, so that any owner can repeat the measurements on their own robot and improve them. The purpose is interoperability: running the robot's own software, and other software, against a faithful model of the body. What the simulated robot does differently is in the [known limits](../../docs/known-limits.md#switchbot-k10).

The drawing of the robot in the apps (`robot/`) is an original parametric model made for this project, Apache-2.0, shaped by the figures below and a phone scan of a K10+; no photograph or scan is part of it. The dust bin, and the mop cloth with its plate, are drawn while they are on the robot; under the cloth the main brush is drawn still. The drawing of the station (`dock/`) is estimated from published pictures and manuals, not measured.

## The station

[`dock.sdf`](dock.sdf) is the K10+'s own station: it stands wherever a scene stands one, and a session starts with the robot backed onto it. While the robot's contacts press the station's, its charger sees a 24 V supply: it says so on a pin and on an analog input, and charges the pack while the software enables it, at a constant current and then, with the pack's terminals held at 16.8 V, at a falling one, as the MP2659 on the board does; the pack is full at 16.48 V.

Four infrared emitters in the station send their codes at the same time, and the robot steers by which of them each of its receivers sees. Placed in each of the seven zones in front of the station, the original kernel in the simulator reads the codes expected there, on all three receivers. The receivers' middles are 50 mm above the floor (measured by hand on a K10+, about 2 mm either way); the directions and apertures of emitters and receivers are estimates. The original software drives back to the station, finds its infrared and, with its scanner, its round bay, and turns round in front of it, but does not yet [seat itself on it](../../docs/known-limits.md#switchbot-k10).

The robot backs into a round bay under the tower. Its wall is what the scanner sees of the station: the simulated station has it as flat pieces along the curve of the drawing. Without it, with a flat wall there, the original software did not turn round at all. In the middle of the bay, below the scanner's height, is the mouth through which the station empties the dust bin: the robot's rear comes to rest on it with its bars on the springs. Its place and size are the drawing's; its seal, which gives, is taken as rigid.

The robot backs onto its station: its two charging bars are on its rear face, about 33 degrees to each side of straight back, 135 mm apart, as a phone scan puts them. Of the three infrared receivers its kernel knows, two are taken to look forward through the front window and the third about 66 degrees right of forward, through the dark slot on that side of the bumper: an assumption, as nobody has traced the wires. That slot also holds an infrared emitter, which is not modelled. The original software was not seen to take a distance from it: its converter inputs, its log and its bus show none, on the robot or here. That the third is the one on `GPIO2_B5` follows from the other two being at the front. Which of the front two is on `GPIO1_C2` (left of forward) and which on `GPIO1_C1` (right) follows from what the original software counts on each while it comes up to the station, against the kernel's own names for the two pins; neither was traced on a board. The apps and the library call it `top`, the name of the third receiver on robots that have it there.

Every figure of the station and of the charger is an estimate: the station's shape and contact places, its supply's current, the charge current and the divider in front of the station's voltage. None was measured on a station: the recordings of a K10+ were made away from it.

## In an app

Choose **SwitchBot K10+** in the session settings. Its one processor, the RK3308, takes a firmware library, such as the [sweep example](../../examples/sweep/), or your robot's flash image. The desktop app runs the flash image on a Mac with Apple silicon. All three apps run firmware libraries.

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

## Method

1. **Parts.** Photograph the board and look its chips up in their data sheets. The maker's specification gives mass, size, battery and suction.
2. **Console.** The robot has no secure boot, and its U-Boot can be interrupted from the serial console with Ctrl+B or Ctrl+D.
3. **Flash image.** `rkdeveloptool` over micro-USB, with the robot's own loader, does not read the NAND areas that hold the root and user file systems. With another loader sent straight into RAM, the whole NAND can be read through the SPL. Nothing is written to the robot.
4. **Original software in the simulator.** It runs from that image, so it can be watched against a body whose every movement is known.
5. **The robot's logs.** The image holds them: pack voltage and sensor readings as numbers.
6. **The running robot.** What its programs tell each other while it cleans gives wheel currents, speed and scanner noise. Listening takes a shell on the robot: an SSH server such as dropbear and a user of your own with your own key, added to its root file system. **This changes the robot, at your own risk: a mistake can leave it unable to start.** Then listen only, and send what you hear to the computer instead of storing it on the robot. Leave the analog converter's files under `/sys/bus/iio` alone: in the simulator, reading them beside the robot's own programs stopped its kernel.

Steps 1 to 5 leave the robot as it was. Read the image before step 6.

## Figures

*Ruler*: measured by hand on a K10+, with a ruler or a tape, to about 2 mm. *Scan*: read from a 3D scan of a K10+ taken with a phone; good to a few mm. *Kitchen scale*: a K10+ standing with a scale under each wheel and the castor, or with a wheel pressed onto one. *Room* (step 6): measured on a K10+ while it cleaned a room, in vacuum mode without the mop pad, over 16 minutes. *Logs* (step 5): numbers from the robot's own logs. *Simulator*: the original software against the simulated body, comparing its figures with what the body did. A *log unit* is what the robot's software gives wheel currents in.

The last column names what the figure sets in `robot.sdf`; "a check" sets nothing and is compared with the simulated robot.

| Figure | Value (range) | Source | What it sets |
| --- | --- | --- | --- |
| Wheel current driving straight | 13 to 15 log units (median of each wheel; 99 %: 19 to 21) | room | `current_ma` |
| Wheel current turning in place | 12 to 13 log units (99 %: 29) | room | a check |
| Wheel current crossing a low sill | peaks of 18 to 41 log units | room | a check |
| Wheel current, highest | 48 log units in the room, 73 in the logs | room, logs | `resistance_ohm`: the simulated wheel held against a wall draws 57 to 69. The logs hold only averages of 36 and more, so they say nothing about driving |
| Speed crossing a low sill | 0.22 to 0.27 m/s | room | a check |
| Scanner noise at rest | from one reading to the next 0.7 mm at 0.8 m and 2 mm at 2.6 m; a whole turn from the next under 1 mm | room | `sim:range_noise` |
| Log units for each volt at the converter | 131 (118 to 157) | simulator | turns 13 to 15 units into about 0.1 V |
| Current at which the software reports slip | 72 log units | simulator | a check |
| Wheel duty against speed, steady driving | 0.03 to 0.09, and 1.77 to 2.05 more for each m/s (both wheels, three cleanings); 0.54 to 0.57 at 0.26 m/s | room | the two rows below |
| Back EMF at the axle | 0.91 V for each rad/s, at a pack of about 16 V | room | `back_emf_v_per_rad_s`, `torque_nm_per_a` |
| Wheel friction at the axle | 0.06 Nm; what the wheel loses in rolling is in it | room, with the resistance below | `friction` |
| Motor resistance at the axle | 14.56 ohm, 0.9 Nm at 14.4 V | reckoned: with the back EMF and the duty above, a wheel held against a wall then draws some 60 to 70 log units | `resistance_ohm`, `effort` |
| Full scale of the wheel current | 1186 mA | estimate: the free wheel's 66 mA is the measured current driving straight | `current_ma` |
| Way for each encoder pulse | 0.319 mm (0.315 to 0.321), the scanner's distances against the wheels in three cleanings | room | `ticks_per_wheel_revolution` |
| Distance between the wheels | 137.5 mm between the middles of the tyres: 123.5 mm between their inner edges, and 14 mm wide each. The robot's own configuration says 138 mm | ruler | `track_width`, the wheels' poses, the tyres' `length` |
| Wheel travel | standing on the floor the wheels are pushed fully in; lifted, they hang 20 mm lower (29 and 9 mm out of the lowest face of the underside) | ruler | the limits of `suspension_left` and `_right` |
| Height of the underside | standing: front bumper's lower edge 21 mm, beside the wheels 20 mm. At the rear it starts to come down 87 mm behind the axle to the dust bin's lip, 105 mm wide, lowest edge 9 mm up. The main brush's housing hangs lower and floats | ruler | the collisions `shell`, `body` and `rear_lip` |
| Steps of the underside | about 10 mm up at the label plate between the wheels, about 13 mm around the castor's seat; the rear slope ends about 120 mm behind the axle | scan | the collisions `label_plate`, `caster_seat` and `rear_lip` |
| Outline of the dust bin's lip | follows the round rear of the shell and stays inside it | photographs from behind, the drawing | the three pieces of the lip, `rear_lip`, `rear_lip_middle` and `rear_lip_end`, each shorter than the next narrower one |
| Bumper travel | 4 mm | ruler | the limit of `front_bumper_slide` |
| Bumper switch | clicks at 3 mm; the bumper goes on 1 mm more. The K10+ lowered nose down onto a kitchen scale reads 420 g at the click: the spring and the bumper's own weight, so with the estimated 120 g of bumper the spring gives 300 g, 2.94 N | ruler, kitchen scale | `trigger_displacement`; with the force at rest, the bumper's `spring_stiffness` |
| Bumper switch opening again | 0.5 mm | estimate: fitted to how long the presses of one real robot last (median 158 ms, frontal 188, side 152) | `release_displacement` |
| Force holding the bumper out at rest | 0.35 N | estimate | `spring_reference` |
| Left and right bumper switch near the middle | a push from the front clicks left, right or both | observation; the overlap of 10 degrees each way is an estimate | the switches' angle ranges |
| Friction of the bumper's rubber lip | 0.6 | estimate: not measured, it changes with dust, damp and material | `mu` of the collision `shell`; against a wall the lower of the two counts, the wall's 0.5 |
| Turning on the floor | as with wheels 144 mm (141 to 147) apart: the wheels' way against the gyro in 223 turns on the spot and 108 arcs, so the tyres slip a little | room | for comparison only |
| Scanner speed | 312 rpm (a turn every 192 ms, 99 %: 203 ms), 5060 readings | room | `update_rate` |
| Scanner points a turn | 400 | logs | `samples` |
| Scanner angle zero | 123.7 degrees clockwise from forward, within about half a degree, on one robot: the walls of a measured room in the software's scans, and the angles the cap's posts hide from the laser. The model has a rounded 124, as no design figure is known | room, simulator | `sim:phase_deg` of the scanner; `sim:zero_error_deg` in `units/first.sdf` |
| Scanner beam in the scan plane | at free-standing edges with a step under about 10 % of the distance, readings lie between the two surfaces, over 0.2 samples at 0.5 m, 0.6 to 0.7 at 1.2 m and 1.2 to 1.4 at 2.5 m; with larger steps almost none do. A divergence of 1.4 degrees (0.8 and 2.0 fit worse) with a merge step of 0.1 gives 0.2 to 0.3, 0.6 to 0.9 and 1.4 there. The head's turning during a sample is in the figure and could not be told apart; the height of the beam was not measured | room, three cleanings in a bathroom | `divergence_deg` and `merge_step` of `sim:beam` |
| Scanner on black things: share of rays with no echo | three cleanings of one real K10+ in one bathroom, against the same poses in the simulator. A glossy black bin: all beyond 25 degrees from head on up to 0.25 m, 14 % at 0.4 m and 10 to 25 degrees, 1 to 2 % head on from 0.5 to 2 m. Matt black plastic legs and posts: 20 to 50 % up to 0.75 m, 7 to 14 % beyond 1 m (measured on the legs; three posts lost 15 to 41 %). A dark window of a water station: 40 to 80 % at 0.2 m, 5 to 30 % at 0.6 m. A cell seen too seldom repeats its neighbour | room | `sim:finish` |
| Scanner through glass: share lost of what reads the wall behind a pane in the model | two cleanings of one real K10+ (lit and dark) in a bathroom with two panes, one behind the other, against the same poses in the simulator. Mostly 7 to 19 % from 14 to 43 degrees on the pane (57 % at 14 degrees with the wall at 0.6 m, 47 % at 43 degrees beyond 3 m), 60 to 87 % at 65 degrees | room | `sim:finish` `glass` |
| Scanner on a dark window: range | 21 mm (18 to 24) farther than the white plastic beside it, stepping at the window's edges | room | `range_offset_mm` of `black_window` |
| Scanner wavelength | 793 nm | estimate | `wavelength_nm` of `sim:beam` |
| Wall sensor reading | 15, constant, 7006 readings | logs | the sensor is left out |
| Vertical acceleration while running | 10.0 m/s² (9.1 to 11.0), 7030 readings | logs | `active_rms` of `sim:vibration` |
| Gyro bias | about 0.9 on two axes, unit not known, 81 readings | logs | nothing: `bias_stddev` of the gyro, 0.5°/s, is an estimate |
| Pack voltage | 15.6 V (13.7 to 16.1; highest 19.8), 3059 readings | logs | checks the described pack |
| Divider in front of the pack's voltage | 11 | estimate | `pack_divider` |
| Weight on the wheels and castor, standing | left 890 g, right 926 g, castor 650 g: 2.466 kg, so with the castor's wheel 72 mm ahead of the axle the centre of mass is 19 mm ahead of it and 1 mm to the right | kitchen scale | the links' `mass` and the chassis' inertial `pose` |
| Load that pushes a wheel fully in | 610 g | kitchen scale | the suspensions' `spring_stiffness` and `spring_reference`; checked in the physics tests |
| Point where the wheel drop switch operates | 16.4 mm out from the upper stop | estimate | `wheel_drop_switch_trigger` |
| Castor | wheel 18 mm across at its middle and 16 wide. The real roller is a barrel, thinner at its ends; physics keeps a cylinder | ruler | the collision `roller` |
| Castor's fork pivot | 82 mm ahead of the axle, on the middle. A tape had given about 88 | scan | the pose of `caster_fork` |
| How far the castor's wheel trails its pivot | 10 mm, so it stands 72 mm ahead of the axle while driving forwards | ruler | the pose of `caster_wheel` |
| Brushes | main brush's axis 60 mm behind the axle; side brush's axis 73 mm ahead and 80 mm to the right | ruler | `main_brush`, `side_brush` |
| Scanner | beam 83 mm up; cap 69 mm across, its top 92 mm up | ruler | the pose of `lds`, the collisions `turret` and `cap` |
| Scanner's beam upwards | 0.96 degrees, the same all round: at 1 m it passes 100 mm up, meeting from 0.9 m on an edge it passes under from nearer. It rests on the 83 mm above | room | `sim:beam_elevation_deg` |
| Scanner's axis | 10 mm ahead of the shell's centre, on the middle. The shell is taken to be centred on the axle; no figure from the robot's own configuration is known for it | scan | the x of `lds`, `turret` and `lds_cap` |
| Circle on which the cap's posts stand | 32.7 mm radius, 1.8 mm inside the cap | estimate | `cap_radius` |
| Width of each of the cap's three posts, seen from the axis | 9 degrees: in three cleanings the scanner lost about 57 of its 400 points a turn to six sectors, one for the laser and one for the receiver at each post | room | `sim:blind_sector_deg` |
| Floor sensors | three windows: middle 113 mm ahead of the axle and about 20 mm up; sides 30 mm ahead, 102 mm to each side and about 21 mm up, so at 9:30, 12 and 2:30 o'clock seen from above, looking straight down | ruler (tape, 2 mm); the heights derived from the tape's offsets and the scan's underside, open by a few mm; its running software claims emitter pads for right, middle and left only | `cliff_left`, `cliff_front`, `cliff_right` |
| Level of an emitter's pad that lights it | low | simulator: the software sees floor only where the reading with the pad low is the higher one; not checked on a robot | `active` |
| Floor sensor over floor and over nothing | 1.4 V and 0.2 V | estimate | `floor`, `dark` |
| Places of the parts | 8 mm either way | photograph | poses |
| Inertial sensor (ICM-42607-P, under the main board) | 49 mm ahead of the axle and 7 mm to the left (about 5 mm either way), 45 mm up (about 15 mm) | photos of both sides of the board, the buttons on the cover as the reference along the body; checked in x and y against the robot's accelerometer and gyro while it cleaned a room (47 to 53 mm, 5 to 9 mm) | the pose of `imu` |
| Inertial sensor's axes | face down and turned a quarter: the chip's +y points ahead | the robot's own messages while it cleaned (step 6): speeding up forward shows on their -y, the pull of a turn on x, a turn to the left as positive z; with the chip's +x ahead the simulated robot showed forward on +x | the pose of `imu` |
| Inertial sensor's delay | the gyro's rate reaches the chip 40 ms (about 10 either way) after the turn; the cause is not known | the gyro behind the wheel counts in four cleanings (step 6), against the same measure in the simulator | `latency` of `angular_velocity` |
| Diameter, height, battery, 30 W, 2500 Pa, one side brush | | maker's specification | |

## Keep private

No vendor code or text is in this repository, and no flash image. An image holds what is personal to its robot and home: keep yours to yourself.
