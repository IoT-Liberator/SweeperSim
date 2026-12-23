# UI strings

English is the base and only required UI language; these strings are kept as localisable resources (see `README.md`, "Language"). The first column is the Romanian string as it appears in the mock-up and in the screenshots in `assets/`; the second is the English string to use in the application; the third says where it appears. Strings that are identical in both languages (technical names, units, symbols) are listed only where they are part of a longer string or where a document gives them as a label.

Numeric values inside strings (times, counts, thresholds) are mock-up placeholders; see "Precedence rules" in `README.md`.

## Screens, navigation, toolbar and menus

| Romanian (mock-up) | English | Where it appears |
|---|---|---|
| Simulare | Simulation | screen name; segmented control / view switcher / NavigationView destination (`01`, `05`, `06`, `07`); macOS menu "Simulare ▸" (`05`) |
| Focus MCU | MCU Focus | screen name; segmented control / view switcher / NavigationView destination (`01`, `05`, `06`, `07`) |
| — | Mechanics | macOS screen, segmented control and View menu (⌘3) |
| — | Simulation (⌘1), MCU Focus (⌘2), Mechanics (⌘3) | screen picker tooltip |
| Pauză | Pause | toolbar/CommandBar/header command, macOS menu, state "Pause" (`01`, `05`, `06`, `07`, `08`) |
| Reluare | Resume | toggle state of the Pause command (`04`, `05`, `07`) |
| Oprește | Stop | toolbar/CommandBar command, menu item (`05`, `06`, `08`) |
| Oprește simularea | Stop simulation | GNOME main menu (`07`) |
| Resetează | Reset | toolbar/CommandBar/header command (`05`, `06`, `07`, `08`) |
| Pas | Step | command (`04`, `05`, `07`, `08`) |
| Pas 1 instrucțiune | Step 1 instruction | tooltip / command name (`05`, `08`) |
| 1 instr. | 1 instr. | Windows CommandBar label (`06`); string list in `04` |
| Viteză | Speed | menu item, toolbar speed menu (`04`, `05`) |
| 1× ▾ / „1×” | 1× ▾ / "1×" | speed menu button (`05`, `06`, `07`) |
| Spațiu | Space | shortcut name for Pause/Resume (`05`, `06`, `08`) |
| Roborock S50 ▾ | Roborock S50 ▾ | robot menu in the Windows CommandBar; macOS window title (`05`, `06`) |
| Explorare V6 · rulează | Exploration V6 · running | macOS window subtitle (`05`) |
| Setări | Settings | NavigationView settings destination (`06`) |
| Sistem / Luminos / Întunecat | System / Light / Dark | theme choice on the Windows Settings page (`06`) |
| Aspect (Luminos / Întunecat / Sistem) | Appearance (Light / Dark / System) | GNOME main menu (`00`, `07`, `10`) |
| Scurtături de tastatură | Keyboard Shortcuts | GNOME main menu (`07`) |
| Despre | About | GNOME main menu (`07`) |
| Scenă · MCU STM32 · SoC R16 · Analizor | Scene · STM32 MCU · R16 SoC · Analyzer | future macOS sidebar entries (`05`); the same view names as future Windows NavigationView entries, "R16 SoC, Analyzer" (`06`) |
| Linux · STM32 · Analizor | Linux · STM32 · Analyzer | GNOME dock tabs at small width (`07`) |
| Alege robotul | Choose robot | string list (`04`) |
| Alege un robot | Choose robot | empty-state action when no robot is loaded (`01`) |
| Încarcă firmware | Load firmware | empty-state action when no firmware is loaded (`01`) |

## Scene

| Romanian (mock-up) | English | Where it appears |
|---|---|---|
| Traseu | Trail | layer chip (`01`, `04`, `06`) |
| — | Layers | scene layer group and compact menu |
| — | Main brush / Side brush | independent layer chips beside Trail |
| — | Brush estimates · Clean or Spot + motion | legend when either brush is shown |
| — | Side arcs · one point per brush at nominal rpm | side brush legend |
| — | The engine reports no brush motor signals. Marks follow movement after an acknowledged Clean or Spot request. SIL uses queued keys. Dock stops the marks. | brush help and accessibility hint |
| — | The green band shows the model’s main brush width and position. | main brush help and accessibility hint |
| — | Each arc traces one point on the sweep radius at the model’s normal speed. It starts at +X and sweeps towards the centre for illustration. Direction, phase and actual speed are estimated. | side brush help and accessibility hint |
| — | This model has no available main brush geometry. | unavailable main brush |
| — | This model lacks side brush geometry or normal speed. | unavailable side brush |
| Lidar | Lidar | layer chip (`01`, `04`, `06`) |
| Contacte | Contacts | layer chip (`01`, `04`, `06`) |
| Zone | Zones | layer chip (`01`, `04`, `06`) |
| De sus | Top | view selector (`01`, `06`) |
| Izometric | Isometric | view selector (`01`, `06`) |
| Centrează pe robot | Centre on robot | follow toggle in the zoom controls (`01`, `04`) |
| — | Stop following the robot | help when following |
| Explorare V6 · în execuție | Exploration V6 · running | scene HUD (`01`) |
| X, Y, Yaw | X, Y, Yaw | scene HUD (`01`) |
| Realitate (SDF) · 9 zone · celulă 5 cm | Reality (SDF) · 9 zones · 5 cm cell | scene HUD (`01`) |
| BUMP · față-stânga · t = 6.658 s | BUMP · front-left · t = 6.658 s | contact marker label in the scene (`01`, `04`) |
| 25 · curățare | 25 · cleaning | cleaned-zone label in the scene (`01`) |
| Harta robotului | Robot map | inset title (`01`, `04`); string list (`04`) |
| SLAM | SLAM | badge on the inset (`04`) |
| — | Middle map in its original orientation until aligned | comparison before registration |
| — | Middle map shown turned by %.1f° | comparison after registration |
| — | Ideal scan · 5 cm cells · Free means floor at the cell centre with no obstacle in the scanner band. | comparison legend |
| — | Generating ideal scan… | comparison while the house mesh is being read |
| — | Ideal scan unavailable. Check the scene mesh and robot model. | comparison if the cut fails |
| LoadMap_Failed → mapare nouă | LoadMap_Failed → new mapping | map status line (`01`, `04`) |

## Robot twin, physical buttons, telemetry

| Romanian (mock-up) | English | Where it appears |
|---|---|---|
| Robot · live | Robot · live | twin panel header (`01`, `04`) |
| Senzori și geometrie din SDF | Sensors and geometry from SDF | twin panel header, right side (`01`) |
| FAȚĂ | FRONT | mark at the top of the twin (`04`) |
| sus / dedesubt | top / underneath | twin legend (`04`) |
| Gol față-st. | Cliff front-left | twin callout; `robot-s50.json` (`04`) |
| Gol față-dr. | Cliff front-right | twin callout; `robot-s50.json` |
| Gol lateral-st. | Cliff side-left | twin callout; `robot-s50.json` |
| Gol lateral-dr. | Cliff side-right | twin callout; `robot-s50.json` |
| Urmărire perete | Wall follow | twin callout; `robot-s50.json` |
| IR stație ×3 | Dock IR ×3 | twin callout; `robot-s50.json` |
| Roată stângă | Left wheel | twin callout; `robot-s50.json` |
| Roată dreaptă | Right wheel | twin callout; `robot-s50.json` |
| IMU BMI160 | IMU BMI160 | twin callout; `robot-s50.json` |
| Bumper | Bumper | twin callout; `robot-s50.json` |
| LiDAR | LiDAR | twin callout; `robot-s50.json` |
| contact | contact | text beside the bumper arc when a switch is closed (`01`, `04`, `08`) |
| liber | clear | original mock-up (`04`). The live inspector shows the wall ADC code and bumper switch levels. |
| activ | active | part of the LiDAR value "5 Hz · activ" → "5 Hz · active" (`04`) |
| fără semnal | no signal | no run or no sample available (`01`, `08`) |
| — | not modelled | muted state when the running model has no corresponding sensor input |
| — | floor / drop | cliff state beside the ADC count or SIL bit |
| — | open / closed | left and right bumper switches, with shell travel in mm |
| — | selected / not selected | wall sensor help, indicating whether PA0 currently carries the wall code |
| — | Gyro X Y Z / acceleration X Y Z | IMU help and accessibility values in rad/s and m/s². The callout uses ω and a in the same order. |
| — | forward / reverse / stopped | direction of wheel travel in help and accessibility values |
| — | Physics truth. Forward speed of the body in mm/s and yaw rate in rad/s. | Velocity tile help |
| Butoane fizice | Physical buttons | right column section (`01`); string list (`04`) |
| Start / Clean | Start / Clean | physical button A (`01`, `04`; `robot-s50.json`) |
| Dock / Home | Dock / Home | physical button B (`04`; `robot-s50.json`) |
| Spot | Spot | physical button C (`01`, `04`; `robot-s50.json`) |
| Butoane A·B·C | Buttons A·B·C | analyzer channel; MCU bench node (`01`, `04`; `analyzer-channels.json`) |
| Telemetrie | Telemetry | right column section (`01`, `04`) |
| Poziție | Position | telemetry tile (`01`) |
| Viteză | Velocity | telemetry tile (`01`); the Romanian word is the same as for the speed menu |
| Motoare PWM | Motors PWM | telemetry tile (`01`) |
| stânga / dreapta | left / right | telemetry tile sub-values (`01`) |
| Encodere | Encoders | telemetry tile (`01`) |
| impulsuri | pulses | encoder tile unit (`01`) |
| IMU · SPI2 | IMU · SPI2 | telemetry tile (`01`) |
| Lidar · R16 | Lidar · R16 | telemetry tile (`01`) |
| raze | rays | lidar tile unit (`01`) |
| stare | state | lidar tile sub-value (`01`) |
| Inspector complet › | Full inspector › | link in the telemetry section (`01`, `04`) |

## Dock: consoles and analyzer

| Romanian (mock-up) | English | Where it appears |
|---|---|---|
| Linux UART0 | Linux UART0 | console panel title (`01`, `04`) |
| STM32 USART1 | STM32 USART1 | console panel title (`01`, `04`) |
| R16 · N linii | R16 · N lines | Linux UART0 header, right side (`04`); `01` describes it as "R16, line count" |
| MCU · 18 linii | MCU · 18 lines | USART1 header, right side (`01`) |
| Comandă UART0 | UART0 command | input field (`01`, `04`, `05`) |
| Trimite | Send | button next to the input field (`01`, `04`) |
| USART1 · doar citire | USART1 · read-only | label of the read-only console (`04`) |
| Analizor logic | Logic analyzer | dock panel title and tab (`01`) |
| Octeți | Bytes | analyzer tab (`01`, `04`) |
| — | Physics | analyzer tab on the robot and the bench |
| — | Analyzer domains | domain menu when the two toggles do not fit |
| 20 ms ▾ | 20 ms ▾ | time window selector (`04`) |
| MCU | MCU | analyzer domain toggle (`01`, `04`; `analyzer-channels.json`) |
| Linux | Linux | analyzer domain toggle (`01`, `04`; `analyzer-channels.json`) |
| LINUX · R16 | LINUX · R16 | analyzer group header (`04`; `analyzer-channels.json`) |
| MCU · STM32 | MCU · STM32 | analyzer group header (`04`; `analyzer-channels.json`) |
| Ultimul transfer | Last transfer | playback cursor jump (`01`, `04`) |
| 6658.218 ms | 6658.218 ms | playback cursor time (`04`) |
| UART0 TX/RX | UART0 TX/RX | analyzer channel (`analyzer-channels.json`) |
| LiDAR · UART | LiDAR · UART | analyzer channel (`analyzer-channels.json`) |
| IMU · DRDY | IMU · DRDY | analyzer channel (`analyzer-channels.json`) |
| PE9 · Stânga | PE9 · Left | analyzer channel (`analyzer-channels.json`) |
| PE11 · Dreapta | PE11 · Right | analyzer channel (`analyzer-channels.json`) |
| FA A0, APP_DONE, 18 B | FA A0, APP_DONE, 18 B | byte-block labels on the timeline (`04`) |

## Physics

| Romanian (mock-up) | English | Where it appears |
|---|---|---|
| — | Rapier · 400 Hz | analyzer source |
| — | At cursor / Latest sample | reading column and follow button |
| — | Body +X forward, +Y left, +Z up · +g at rest · Spring + compressed · Bumper + inward | plot legend |
| — | Roll ° / Pitch ° / Accel X m/s² / Accel Y m/s² / Accel Z m/s² / Yaw °/s | body lanes |
| — | Spring L mm / Spring R mm / Wheel L rpm / Wheel R rpm / Rim L m/s / Rim R m/s | suspension and drive lanes |
| — | Load L N / Load R N / Slip L / Slip R / Castor ° / Bumper mm | support, swivel and contact lanes |
| — | yes / no | slip at the cursor |
| — | No physics samples yet / No physics samples in this window | empty history or gap |
| — | Physics history starts at N ms / N samples dropped | retained range and reader overrun |
| — | Use the left and right arrows to move by one physics step. Return pins the cursor. Escape leaves the timeline. | keyboard hint |

## Mechanics

| Romanian (mock-up) | English | Where it appears |
|---|---|---|
| — | 3D robot mechanics | accessible scene name |
| — | Model preview | stopped model picker |
| — | Roborock S50 / Roborock S6 Pure / Xiaomi Mijia G1 (MJSTG1) | model names |
| — | Neutral pose / Live / Paused / Last pose | source status |
| — | Unknown model / The robot model could not be read. | unavailable geometry |
| — | Show in Mechanics / Robot / Robot & dock / Dock | inspection subject for all four models |
| — | Charging dock preview | accessible name for the static dock |
| — | Top / Underside | overhead and bottom camera presets |
| — | Label | S50 plate close-up when local artwork is present |
| — | Main brush / Side brush / Side brushes | independent roller and sweeper controls with nominal rpm from the SDF. The MJSTG1 pair shares one switch. |
| — | Slow motion · 0.1× | preview speed for all brushes |
| — | Brush motion · estimated | estimated rotation during cleaning |
| — | Joint positions | joint readouts on all robots |
| — | Left wheel / Right wheel / Left suspension / Right suspension | drive readouts |
| — | Castor swivel / Castor roller / Bumper / Scanner cap / LiDAR | joint and scanner readouts |
| — | Rotate left / Rotate right / Tilt up / Tilt down | orbit buttons |
| — | Zoom out / Zoom in / Reset camera | camera buttons |
| — | Drag to orbit · Scroll or pinch to zoom | camera hint |

## Status bar, title bar, synchronisation chip

| Romanian (mock-up) | English | Where it appears |
|---|---|---|
| Rulează | Running | status bar / Windows title bar (`01`, `06`); string list (`04`) |
| T+ | T+ | simulated time prefix (`01`, `06`) |
| MCU local | local MCU | status bar item (`01`) |
| tick / Tick | tick / Tick | status bar / Windows title bar (`01`, `06`) |
| Timp modelat · 72 MHz | Modelled time · 72 MHz | status bar, right side (`01`, `06`) |
| Rapier · scenă V6 | Rapier · scene V6 | status bar, right side (`01`, `06`) |
| Rapier / MCU / Linux | Rapier / MCU / Linux | synchronisation chip elements (`04`) |
| 1.01× | 1.01× | real-time factor in the chip (`04`) |
| Δ 0.044 ms | Δ 0.044 ms | offset in the chip (`04`) |
| MCU întârziat | MCU lagging | out-of-sync text in the chip (`04`) |

## MCU Focus

| Romanian (mock-up) | English | Where it appears |
|---|---|---|
| Cortex-M3 emulat | Emulated Cortex-M3 | CPU card title (`01`); string list (`04`) |
| Registre | Registers | string list (`04`) |
| Toate registrele CPU › | All CPU registers › | link in the CPU card (`01`, `04`) |
| Periferice | Peripherals | list title (`01`, `04`) |
| Banc MCU · full.bin | MCU bench · full.bin | diagram title (`01`) |
| sincron cu Rapier | synchronous with Rapier | caption in the chip node (`01`) |
| Allwinner R16 (Linux · UART0) | Allwinner R16 (Linux · UART0) | bench node (`01`) |
| Consolă USART1 | USART1 console | bench node (`01`) |
| LED·TIM2 CH3 | LED·TIM2 CH3 | bench node (`01`) |
| neconfirmat fizic | not physically confirmed | marker on the dotted LED link (`01`) |
| IMU Bosch (SPI2·DRDY) | Bosch IMU (SPI2·DRDY) | bench node (`01`) |
| Motor stâng | Left motor | bench node (`01`) |
| Motor drept | Right motor | bench node (`01`) |
| Encodere (262 imp/rot · 50 Hz) | Encoders (262 pulses/rev · 50 Hz) | bench node (`01`) |
| Encodere, 262 impulsuri pe rotație, 50 Hz | Encoders, 262 pulses per revolution, 50 Hz | accessible name of the encoders node (`04`) |
| Bumper (GPIO · prag 4.5 mm) | Bumper (GPIO · threshold 4.5 mm) | bench node (`01`) |
| Vedere focalizată: Rapier și Linux rulează în continuare, sincron | Focused view: Rapier and Linux keep running, in sync | diagram subtitle (`01`) |
| Inspector periferic | Peripheral inspector | right panel (`01`, `04`) |
| Context fizic | Physical context | right panel (`01`, `04`) |
| Deschide scena › | Open scene › | link in the physical context panel (`01`, `04`) |

## Accessibility descriptions

| Romanian (mock-up) | English | Where it appears |
|---|---|---|
| Robotul văzut de sus, cu senzorii și starea lor curentă | The robot seen from above, with its sensors and their current state | accessible description of the robot twin (`04`) |
