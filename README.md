# Teleop glove

Hall-sensor data glove for teleoperating a robot hand. Parametric CadQuery models of the
TPU finger parts, the electronics module, and fit tests on a 3D hand model. Design
notes, assumptions and results are in [report.md](report.md).

## Hardware
- **Sensors and magnets:** OH49E linear Hall sensors with Ø3 × 2 mm magnets, 3 sensors per finger. Two sit at the base knuckle (bend and spread), one at the middle knuckle.
- **Electronics:**
  - 16-channel CD74HC4067 mux breakout.
  - Seeed XIAO nRF52840 Sense, whose built-in IMU gives absolute tilt from gravity.
  - The battery goes on a wrist strap.
- **Printing:** finger parts in TPU, printed flat with no supports. The module is rigid (PLA, PETG or ABS).

## Scripts
| script | what it makes |
|---|---|
| `finger_part.py` | finger parts (`python finger_part.py all`), fit-test coupon, clearance checks, previews |
| `hand_module.py` | electronics module (mux + XIAO) |
| `hand_model.py` | loads and poses the rigged test hand (`handmodel/`) |
| `hand_fit.py` | places the module and finger parts on the hand at rest / bent / fist and reports fit and slide |
| `thumb_*.py`, `layout_sketch.py` | thumb and layout studies (report sections 7-9) |

Outputs go to `out/` (`step/`, `stl/`, `preview/`, `fit/`).

## Setup
```
python -m venv .venv && . .venv/bin/activate
pip install -r requirements.txt
```
