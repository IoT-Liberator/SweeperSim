# SweeperSim: how a robot is put together

This is the design the engine is being moved to, one small step at a time. [The module map](architecture.md) says what is there today.

## The idea

Each robot model is a class. It loads its description (the SDF file), puts the robot's body in a room, starts the engines that run the firmware, and carries values between firmware and body. The body knows wheels, volts and contacts, but no chip. A chip knows pins and bytes, but no wheel. Only the class, or the library runner it calls, knows both. Every program reaches a robot through the same session.

```mermaid
flowchart LR
  A["Mac, GTK, WinUI, command line, MCP"] <--> S[Session] <--> R["Robot class, e.g. RoborockS50"]
  D["Description (SDF)"] --> R
  R <-->|"duty, volts, contacts"| W["World: physics and parts"]
  R <-->|"pins, bytes"| P["Processor: emulated chip"]
  R <-->|"duty, sensor values"| L["LibraryRunner: firmware built for this computer"]
```

## The types

**Description** gives every fact about a robot one home. It is data only.
```rust
pub struct Description {
    pub name: String, pub profile: u32, pub board: Option<String>,  // board: which class fits
    pub processors: Vec<ProcessorSpec>,      // name, chip, role, optional
    pub tightly_coupled: bool,               // true: emulated and library processors never mix
    pub wires: BTreeMap<Signal, String>,     // left wheel PWM -> "mcu:PB1"
    pub body: Model, pub mesh: Option<PathBuf> }   // and sensors, battery, dock contacts
```
A processor's role is motion, navigation, both or neither. Firmware libraries already know the first three. Leaving out an optional processor is not mixing.

**World** is the body in its room. It works in values, so a run without chips builds no chip.
```rust
impl World {
    pub fn new(d: &Description, scene: &SceneConfig) -> SessionResult<World>;
    pub fn next_event(&self) -> Tick;                             // its caller stops there at the latest
    pub fn step(&mut self, until: Tick, drive: &Drive) -> Readings; }  // motor duties in; sensor values, timed changes out
```
**Processor** lets pins, inspection and tracing be written once for all chips.
```rust
pub fn open(chip: &ProcessorSpec, program: Program, circuits: Vec<Circuit>, end: Option<Tick>)
    -> SessionResult<Box<dyn Processor>>;                     // end of the run: no jump goes past it
pub trait Processor {
    fn begin(&mut self, until: Tick) -> SessionResult<Tick>;      // up to here the others may already run
    fn finish(&mut self, out: &mut Vec<Happened>) -> SessionResult<Tick>;  // where it stopped; bytes and changes, timed
    fn reset(&mut self) -> SessionResult<()>;
    fn send(&mut self, port: Port, byte: u8);
    fn point(&self, name: &str) -> SessionResult<Point>;          // looked up once, when the robot opens
    fn set(&mut self, point: Point, value: Value);                // Open, Number or Vector
    fn get(&self, point: Point) -> Value;
    fn registers(&self) -> Vec<Register>;
    fn read(&self, from: u64, bytes: usize) -> Option<Cow<[u8]>>; }   // lends RAM, changes nothing
```
One idea covers everything outside code needs from a chip: **a circuit that must answer firmware at once is handed to its chip at `open`, lives beside it and publishes values at named points, like pins.** The charger publishes the limits firmware set, the IMU when it next samples. A serial port publishes how many bytes wait, or `Open` if nobody listens.

**Robot** is what a class must do. The order in which it serves chips and parts decides the result, so it is code.
```rust
pub trait Robot {
    fn advance(&mut self, until: Tick) -> SessionResult<Report>;  // where it stopped, events, latest state
    fn input(&mut self, input: Input) -> SessionResult<()>;
    fn inspect(&mut self, slot: &SlotId, what: Inspect) -> SessionResult<Inspected>; }
```
It replaces the private trait `Plan` and its two session loops; one loop remains. **LibraryRunner** is an engine, not a robot: it owns a `World` and calls firmware libraries every millisecond.

**Time** inside the engine counts 1/72,000,000 s. The S50's motor chip counts in that unit and the published firmware interface carries it, so nothing between them is ever rounded. Other chips convert at their own border; everyone outside sees nanoseconds.

## The classes

`RoborockS50` runs its chips, firmware libraries, or a mix of emulated chips and register libraries (native code driving the emulated chip's registers). `RoborockS6Pure` and `MijiaG1` are short: they load their SDF and offer the library runner, until their wiring is known. A file whose `board` no class knows gets `CustomRobot`: firmware libraries only.

## Threads, and why order never depends on the computer

`RoborockS50` has two halves. The motor chip cannot move between threads, so the class sends its image to the thread that opens it and keeps it, together with the `World`.

```mermaid
flowchart LR
  subgraph T1[Session thread]
    N["Linux half: R16, scanner link"]
  end
  subgraph T2[MCU thread]
    M["MCU half: STM32F103 + World"]
  end
  N -->|"run until t, with these bytes"| M
  M -->|"report: bytes, readings, events"| N
  N <--> K[Linux worker process]
  M <--> F[Physics thread]
  N --> E[(Session events)]
```

Simulated time alone fixes each interval. A half sees only what the other finished in an earlier one. Only the session thread publishes: in each pass of its loop, the MCU report it just collected, then Linux's events. A faster computer changes only the waiting. Sleeping Linux may jump past `until`, never past the run's end; the MCU half then catches up before anything crosses. Other robots have one half, on the session thread.

## One way to build

`SessionConfig` → `create` reads the SDF text once, picks the class with one `match` on `board`, and checks → `start` lets that class load the text and open its engines. The Mac app does this through five C functions (catalog, open, command, read, close); its C drawing helpers stay. MCP keeps one process per session, to contain a crash.

`choices` lists the permitted sets of processors, from the class, the SDF and what this computer can run. Apps draw the list and hold no rule. The engine refuses the rest with one sentence and a stable code.

## One way to read and command

`Observation` (latest state), `Event` (everything since a cursor) and `Input` exist. What only apps get today joins them: contact forces, soft skin, manual drive. Coverage and docking error are computed once, in the engine. A recording is the event stream in a file. People get 3D, agents get JSON.

## Data and code

Data, in the SDF: mechanics, sensors, mesh, processors, roles, coupling, every pin and serial line.

Code: order of service, start-up, one vendor's firmware facts, a scripted stand-in for an absent processor, protocols such as scanner frames, and the chip engines.

Platform code: only I/O (virtualisation included), threads, UI and IPC. A check holds it to a list of files.

## Rejected

- One class driven only by data: start-up and vendor links have behaviour.
- Choosing by the robot's name: breaks on the first edited copy.
- Separate MCU and Linux traits: on the K10+ Linux drives the wheels.
- Parts that hold a chip: library runs would build a pretend one, as today.
- One method per S50 circuit: named points cover them all.
- Nanoseconds inside: one tick is 13.9 of them, so S50 timing would round.

## Does it hold?

**K10+.** Its SDF names `linux` (RK3308, role both) and `radio` (RTL8762C, role neither, optional). `SwitchbotK10Plus` opens Linux alone, with IMU and analog switch beside it, and wires the wheels to its pins. Neither `Processor` nor `RoborockS50` may change for this.

**G1.** Two processors, AM308S and ESP32, roles and wiring marked unconfirmed. `MijiaG1` runs libraries now.

**A robot nobody named.** Copy the S50's SDF, rename it, move a wheel. `board` still says S50, so `RoborockS50` loads it and every program offers every S50 choice.

