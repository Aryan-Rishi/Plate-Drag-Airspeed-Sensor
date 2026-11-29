# Hot-Wire Anemometer PCB: Assembly Checklist

Board: `hot_wire_anemometer.kicad_pcb` (2-layer, 83 × 81 mm). All components mount on the **top** side.

> **No plated through-holes.**
>
> - **Vias:** wire through, solder **top and bottom**.
> - **Through-hole parts:** solder **top and bottom**. Mount them slightly raised so the top pads can be reached.
> - **Exception:** J3 (IDC header) is soldered on the **bottom only**, every pin.
>
> Pours: **top = GND**, **bottom = +5V**. A bridge on the bottom is usually a +5V short.

Work through the sections in order. Tick each box as you go.

## Board map: silkscreen

Vias **V1–V8** are marked in red. J3 pin 1 is circled in blue.

![Silkscreen and board outline with vias marked](board_map_silk.png)

- The R3 and R6 labels overlap (between R4 and R8). Both are 100 Ω.
- R16 is the large rectangle with two big holes (the hot-wire terminals). It has no label.
- Corner holes: unplated M2 mounting holes, nothing to solder. Both pours are cleared to 4.5 mm past each hole centre.

<div style="break-before: page"></div>

## Board map: silkscreen + front copper

Top-side copper (GND pour) with the silkscreen over it. Vias marked in blue.

![Front copper with silkscreen and vias marked](board_map_silk_fcu.png)

<div style="break-before: page"></div>

## 1. Before soldering

- ☐ Both sides inspected for etching defects and slivers bridging a pour to a track
- ☐ No continuity between the top pour (GND) and the bottom pour (+5V)
- ☐ Board cleaned with IPA

## 2. Vias: wire through, solder both sides

| Via | Net | Location | Top | Bottom | Notes |
|-----|-----|----------|-----|--------|-------|
| V1 | V_out_3.3 | Between R23 and C7 | ☐ | ☐ | |
| V2 | +5V | Left of Q4, near C5 | ☐ | ☐ | Bottom on +5V pour (KiCad: WV1) |
| V3 | GND | Right of J3, upper | ☐ | ☐ | Top on GND pour (KiCad: WV2) |
| V4 | GND | Right of J3, middle | ☐ | ☐ | Top on GND pour (KiCad: WV3) |
| V5 | Step_trigger | Right of J3, lower | ☐ | ☐ | |
| V6 | +5V | Between R5 and R24 | ☐ | ☐ | Bottom on +5V pour (KiCad: WV4) |
| V7 | V_out | Below J3 | ☐ | ☐ | Trim flush, next to the J3 shroud |
| V8 | hotwire+ | Just below R2 | ☐ | ☐ | |

- ☐ Every via beeps top pad ↔ bottom pad

## 3. SMD resistors (1206): finish each value before starting the next

| Value | Code (3 / 4-digit) | Resistors | Notes |
|-------|--------------------|-----------|-------|
| **1 Ω**    | 1R0 / 1R00 | ☐ R22 | One pad on the GND pour |
| **22 Ω**   | 220 / 22R0 | ☐ R1 ☐ R18 | Bottom-left |
| **47 Ω**   | 470 / 47R0 | ☐ R7 | |
| **100 Ω**  | 101 / 1000 | ☐ R3 ☐ R6 ☐ R10 ☐ R26 | R3/R6 labels overlap. R10 has one pad on the GND pour |
| **270 Ω**  | 271 / 2700 | ☐ R9 | |
| **620 Ω**  | 621 / 6200 | ☐ R28 | One pad on the GND pour |
| **1 kΩ**   | 102 / 1001 | ☐ R2 ☐ R23 | |
| **10 kΩ**  | 103 / 1002 | ☐ R17 ☐ R20 ☐ R25 | R25 has one pad on the GND pour |
| **11 kΩ**  | 113 / 1102 | ☐ R19 ☐ R21 | R21 has one pad on the GND pour |
| **33 kΩ**  | 333 / 3302 | ☐ R27 | |
| **47 kΩ**  | 473 / 4702 | ☐ R24 | Next to V6 |
| **100 kΩ** | 104 / 1003 | ☐ R4 ☐ R5 | R5 has one pad on the GND pour |
| **150 kΩ** | 154 / 1503 | ☐ R8 | |

22 resistors in total. R11–R15 belong to the Characterisation sheet and are **not** on this board.

## 4. SMD capacitors (1206)

| Value | Capacitors | Notes |
|-------|------------|-------|
| **100 nF** | ☐ C2 ☐ C3 ☐ C4 ☐ C5 ☐ C6 ☐ C7 | Unmarked, so keep them in the tape until placed. All except C6 have one pad on the GND pour |

## 5. Through-hole parts: solder top and bottom

| Part | Value | Orientation | Top | Bottom | Notes |
|------|-------|-------------|-----|--------|-------|
| U2 | MCP6022 (DIP-8) | Notch faces **left** (toward J3); pin 1 bottom-left | ☐ ×8 | ☐ ×8 | **No socket** (it would cover the top pads). Pin 4 is GND (top pour); pin 8 is +5V (bottom pour) |
| Q3 | 2N7000 (TO-92) | Flat face to the silkscreen | ☐ ×3 | ☐ ×3 | Mount 3–4 mm high. Pin 1 = S (GND pour), 2 = G, 3 = D |
| Q4 | ZTX450 (E-Line) | Flat face to the silkscreen | ☐ ×3 | ☐ ×3 | Mount 3–4 mm high. Pin 1 = E, 2 = B, 3 = C (+5V pour). **Check E-B-C against your datasheet** |
| RV1 | 3296W trimmer | Pin 1 on the left | ☐ ×3 | ☐ ×3 | Lift ~2 mm so the pins can be reached. Pins 2 and 3 are joined on the board |

## 6. J3: IDC header, bottom side only

- ☐ Key slot faces the **left** board edge (gap in the silkscreen outline), pin 1 at ▷
- ☐ Seated flush; one corner tacked and checked square before the rest

| Pin | Net | ☐ | Pin | Net | ☐ |
|-----|-----|---|-----|-----|---|
| 1 | +5V (bottom pour) | ☐ | 2 | GND | ☐ |
| 3 | hotwire+ | ☐ | 4 | GND | ☐ |
| 5 | hotwire+ | ☐ | 6 | GND | ☐ |
| 7 | GND | ☐ | 8 | Step_trigger | ☐ |
| 9 | V_out | ☐ | 10 | V_out_3.3 | ☐ |

Pins 2, 4, 6 and 7 (GND) sit next to the +5V pour. Check for bridges.

## 7. R16: hot-wire terminals

| Pad | Net | Top | Bottom | Notes |
|-----|-----|-----|--------|-------|
| 1 (left) | hotwire+ | ☐ | ☐ | Tracks on both sides |
| 2 (right) | GND | ☐ | ☐ | Joins the top GND pour |

- ☐ Nichrome wire attached. It needs nichrome-rated flux (clean it off afterwards) or a mechanical clamp.

## 8. Final checks

- ☐ Flux cleaned off. Every joint inspected on **both** sides (look for leads soldered underneath but not on top)
- ☐ No bridges to the +5V pour (bottom) or the GND pour (top)
- ☐ Each J3 pin beeps through to its destination
- ☐ J3 pin 1 to pin 2 (+5V to GND) reads a few hundred Ω. **Under ~10 Ω means a short**
- ☐ First power-up from a current-limited 5 V supply (50–100 mA). U2 pin 8 reads 5 V relative to pin 4
- ☐ RV1 set to the operating point
- ☐ After mounting with metal screws, still no short between +5V and GND
