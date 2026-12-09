# Geophone – Raspberry Pi Pico 2 W

A DIY geophone recorder project. The geophone signal is read by Pico 2 W with two A/D converters at the same time: the Pico's internal 12-bit ADC (8000 Hz) and an ADS1115 (16-bit 860hz, but measured ~867 Hz). The Pico computes FFT and sends the data to a PC over USB. The Python program `viewer_ready.py` shows the raw data, fft and spectrogram live and records everything to miniSEED files. Most seismology software can open.


![Sensor1](docs/sensor1.jpg)
ADC sensor

-----------------------------------------------------------
![Sensor2](docs/sensor2.jpg)
ADS sensor

## Wiring

| Pico 2 W      | Connect to                      |
| ------------- | ------------------------------- |
| GPIO26 (ADC0) | amplifier output (0-3.3 V)      |
| GPIO4 (SDA)   | ADS1115 SDA                     |
| GPIO5 (SCL)   | ADS1115 SCL                     |
| GPIO6         | ADS1115 ALERT/RDY               |
| 3V3 OUT       | ADS1115 VDD                     |
| GND           | ADS1115 GND and ADDR            |
| -             | ADS1115 AIN0 / AIN1 -> geophone |

![Wiring diagram](docs/wiring.png)

## Setup

### 1. Firmware

#### Option A: prebuilt firmware

Download `geophone.uf2` from [Releases](../../releases) and skip to flashing

#### Option B: VS Code

Install the _Raspberry pi pico_ extension and open this folder and click _compile_

#### Flashing

Hold BOOTSEL, plug in USB and copy `geophone.uf2` to the drive that appears

### 2. Python viewer

```bash
pip install -r requirements.txt
```

Set `PORT` at the top of `viewer_ready.py` to the Pico's serial port (Windows: e.g. `COM7`, Linux: `/dev/ttyACM0`)

## Usage

```bash
python viewer_ready.py
```

- The window shows the waveform, spectrum and spectrogram for both sensors.
- Recordings are saved in `recordings/` (`.mseed`, one file per sensor).
- Recording stops when you close the window.
- To try the viewer without a Pico, set `TEST_DATA = True`.

![Viewer running](docs/viewer.png)
python viewer

If the Pico detects an error, measurement stops and the error is shown in red in the window. Reset the Pico to start a new measurement.

## Test report

| ID   | Test                  | Method                        | Expected result                                   | Result                                            | Verdict |
| ---- | --------------------- | ----------------------------- | ------------------------------------------------- | ------------------------------------------------- | ------- |
| T1   | Startup               | Pico connected, start viewer  | data from both sensors is shown                   | Raw data, FFT, spectogram visible                 | PASS    |
| T2   | DC bias and noise ADC | geophone still for 5 min      | ADC = 2048 counts 1.65v middlepoint               | ADC = 2450 1.95v assymetric margin                | PASS    |
| T2.1 | DC bias and noise ADS | geophone still for 5 min      | ADS = 0 counts 1.65v middlepoint                  | ADS = 150 1.66 practically symmetric              | PASS    |
| T3   | Signal detection      | tap next to the geophone      | event shows on both sensors                       | Raw spike clipping to voltage rails detected      | PASS    |
| T4   | Buffer overflow       | stall the consumer (H key)    | `acquisition_overflow`, measurement stops cleanly | Red error in viewer                               | PASS    |
| T5   | ADC FIFO overflow     | block interrupts briefly      | `adc_fifo_overflow`                               | Red error in viewer                               | PASS    |
| T6   | USB disconnect        | unplug USB during measurement | `usb_output_failed`                               | Just fails silently                               | FAIL    |
| T7   | Long recording        | 24 h recording                | file opens in ObsPy, no gaps                      | opens, gaps and ~1min of ADS measurements missing | FAIL    |
| T8   | Sample hz from phone  | phone vibration motor         | 175hz fft spike                                   | 175hz clear fft spike on both sensors             | PASS    |

![Known sample test](docs/175hztest.png)
still image 175hz vibration

![175hz test gif](docs/viewer175hz.gif)
175hz known sample test gif

![Tap test adc clip on small tap gif](docs/taptest.gif)
light tap on table test gif

### Known issues

- Holding python viewer app header stops consumer -> overflow -> multithreading would fix
