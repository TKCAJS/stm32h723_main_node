# Main node carrier PCB, rev V

KiCad 10 project for the board the WeAct Mini STM32H723 plugs into. 130 x 100 mm, 2 layers,
hand soldered 1206 parts. Open `T89_main_node_interconnect.kicad_pro`; the custom footprints
and the WeAct header symbols are in `lib/`, so a fresh clone is all it needs.

![Top side](layout.png)

- `BOM.csv` is the parts list. F2 and F3 are resettable fuses, 0.2 A **hold**.
- Connector pinouts and wiring are in [`../WIRING.md`](../WIRING.md), pins in
  [`../include/pins.h`](../include/pins.h). Moving a pin here means changing it there.
- J3 pin 3 is printed **AUX** on the board. It is the pin the firmware calls `PIN_ARM_SAFE`
  (PB10), a spare switch input that nothing reads.
- The core board is held down by four M2.5 screws with round spacers, H5-H8. 5 mm outside
  diameter at most, or they foul the header sockets.

Rev U is rev T plus the core board holes, F2/F3 in the wheel and RPM 5 V feeds, test points
TP1-TP8 and pin names by the connectors. No GPIO moved.

Rev V feeds the wheel (J2 pin 4) from 3.3 V instead of 5 V, because that is what the halls
run on, and tidies the layout round C1, C2 and the CAN inputs. **Do not order rev U**: its
5 V would go to 3.3 V halls.
