# Parts list

Everything except the components on the three circuit boards, which are listed in the `bom.csv` files in
[`Electronics/`](Electronics/README.md). Any equivalent part will do. Part numbers are given where a part is hard to
find. In total we paid about 600 CHF, not counting parts that we already had or were given.

## Scan head

| Part | Specification |
|---|---|
| Base and top plate | CNC machined, files in `Mechanics/scan_head/CNC/` |
| Sliding coupler | 3D printed, file in `Mechanics/scan_head/3d_prints/` |
| Piezo disc | Buzzer element, 20 mm steel plate with 15 mm ceramic (PUI Audio AB2072S) |
| Ceramic standoff | Tube, 4.5 mm outside, 1.6 mm inside, 10 mm long (Essentra CER-3) |
| Tip holder | Pin receptacle for 0.20 to 0.33 mm wire (Mill-Max 0621-0-15-15-04-27-10-0) |
| Sample insulator | Piece of single-sided FR4 circuit board |
| Copper sealing ring | 2×, 18 × 22 × 1 mm, clamp the piezo disc |

## Coarse approach

| Part | Specification |
|---|---|
| Stepper motor | Round NEMA 14, 0.9° per step, 0.5 A, 36 × 12 mm (OYOSTEPPER 14HR05-0504S) |
| Fine-thread screws | M3 × 0.20: 1× 15 mm (Thorlabs F3ES15) and 2× 20 mm (Thorlabs F3ES20) |
| Threaded bushings | 3×, M3 × 0.20, 7 mm long (Thorlabs F3ESN1P) |
| Screw knobs | 2×, M3 × 0.20 (Thorlabs F3ESK1) |
| Dowel pins | 6×, hardened steel, 3 × 8 mm, V-grooves of the kinematic mount |

## Tip and sample

| Part | Specification |
|---|---|
| Tip wire | 0.25 mm PtIr, cut to a tip, or about 0.18 mm tungsten, etched |
| Sample | HOPG |

## Electronics and cables

| Part | Specification |
|---|---|
| Circuit boards | Files in `Electronics/` |
| Board standoffs | Brass, M3, hot-glued to the aluminium enclosures |
| Microcontroller | Teensy 4.0 |
| Stepper driver | TMC2208 module |
| Slow-start circuit | IRF520, two 100 kΩ resistors, 100 nF, 10 µF |
| Perfboard | For the slow start, the Teensy and the stepper driver |
| Twinax cable | 32 AWG, for the tunneling signal (Molex 100068-0071) |
| Repair wire | 34 AWG, insulated, connects the scan head to the boards |
| Thin insulated wire | 30 AWG, silicone, for all other cables |
| Cable connectors | JST SH, 1.0 mm pitch, 3, 4 and 6 pins |
| Mainboard cage | Aluminium, 145 × 121 × 39 mm (Hammond 1590XX) |

## Power supply

| Part | Specification |
|---|---|
| Battery and charger | 6S lithium, 1400 mAh, for the analog electronics |
| Battery connector | XT60, panel mount |
| Motor power supply | 12 V power brick |
| Motor supply connector | Barrel jack, 5.5 × 2.1 mm, panel mount |

## Isolation and shielding

| Part | Specification |
|---|---|
| Scan head cage | Aluminium box, 165 × 127 × 73 mm (Hammond 1550WL) |
| Tower pipes | Metal, 22 mm OD, cut to length (3× 77, 46 and 21 cm) |
| Quartz sand | Fills the tower pipes |
| Tower corners | 6×, 3D printed, files in `Mechanics/vibration_isolation/` |
| Springs | 3×, 1 mm wire, cut to length (50 cm), about 120 N/m each |
| Platform | Wooden plate, cut to size, hangs from the springs |
| Weights | 3×, standard 1.25 kg weight plates, screwed to platform |
| Eddy current brake, metal | Thin aluminium sheets, cut and stacked |
| Eddy current brake, magnets | Hard drive magnets |
| Sorbothane | 40 durometer, 3.2 mm thick, a few square centimetres are enough |
| Sound insulation mats | Neoprene, 10 mm thick, line the scan head cage |

## Glue

| Part | Specification |
|---|---|
| Retaining compound | Loctite 648, for the threaded bushings in the plates |
| Epoxy and CA glue | Used in many places |
| Hot glue | For the board standoffs |
