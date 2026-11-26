# CEG3136 Lab 4: Enviro and Motor

Completed source for Lab 4 (STM32L552ZE, STM32CubeIDE). Every highlighted section of the handout is filled in. Three typos in the handout's `timer.c` are fixed, and one page-select bug in `Init_Enviro()` is fixed.

| File | Where it goes in `CEG3136_Lab4` | Status |
|---|---|---|
| `Drivers/Inc/spi.h` | `Drivers/Inc` | typed from handout |
| `Drivers/Src/spi.c` | `Drivers/Src` | **completed** (pins, RCC, GPIO config) |
| `Drivers/Inc/adc.h` | `Drivers/Inc` | from handout |
| `Drivers/Src/adc.c` | `Drivers/Src` | **completed** (`ANALOG` mode) |
| `Drivers/Inc/timer.h` | `Drivers/Inc` | from handout |
| `Drivers/Src/timer.c` | `Drivers/Src` | **completed** (GPIO config) + **3 handout bugs fixed** |
| `Drivers/Inc/mcu.h` | `Drivers/Inc` | adds `FPU_Enable()` (compare with your copy) |
| `Inc/enviro.h`, `Inc/motor.h` | `Inc` | from handout |
| `Src/enviro.c` | `Src` | **completed** (register addresses, compensation, display, FSM) |
| `Src/motor.c` | `Src` | **completed** (pins, direction, init, `rpmScalingFactor`, displays, touchpad) |

All `.c` files were cross-compiled for Cortex-M33 with hard float, using the real ST `stm32l552xx.h`/CMSIS headers. The only warnings were `-Wextra` warnings on the handout's partial struct initializers. The BME680 math was also cross-checked against Bosch's integer reference formulas (see [Verification](#verification)).

---

## 1. Check these against your Lab 1–3 drivers first

I didn't have your `gpio.h`, `touchpad.h` or `display.h`. Calls the handout itself uses are definitely right. The others are my best guess, so compare them with your headers. If a name is different, it's a one-word change.

| Used in | Name I used | Status |
|---|---|---|
| all | `GPIO_Enable(pin)`, `GPIO_Mode(pin, …)`, `GPIO_Output(pin, LOW/HIGH)` | ✅ used by the handout itself |
| `spi.c`, `timer.c` | `GPIO_AltFunc(pin, af)` | ⚠️ copy whatever your `i2c.c` uses to set the AF number |
| `spi.c`, `timer.c`, `adc.c`, `motor.c` | mode names `INPUT`, `OUTPUT`, `ALT_FUNC`, `ANALOG` | ⚠️ match your `GPIO_Mode` enum |
| `motor.c` | `GPIO_Callback(EncA, CallbackEncA, RISE)` | ⚠️ match your GPIO interrupt-callback function and its rising-edge constant |
| `motor.c` | `KEY_CW '1'` … `KEY_CLEAR '0'` (block at top of file) | ⚠️ set to whatever `TouchInput()` returns (`'1'` vs `1`) |
| `enviro.c`, `motor.c` | `DisplayPrint(PAGE, line, fmt, …)`, `ENVIRO`, `MOTOR` | ✅ from handout |

## 2. Integration steps (files I didn't have)

**`display.h`**: add the two pages and bump the page count:

```c
enum { /* ...your existing pages..., */ ENVIRO, MOTOR, PAGES };   // or increase your PAGES constant
```

In `display.c`, add a backlight colour for each new page in `dispColor[]`.

**`main.c`**:

```c
#include "spi.h"
#include "enviro.h"
#include "motor.h"
...
    Init_Enviro();
    Init_Motor();
...
    while (1) {
        // Housekeeping
        ServiceI2CRequests();
        ServiceSPIRequests();     // immediately after the I2C equivalent
        ...
        Task_Enviro();
        Task_Motor();
        WaitForSysTick();
    }
```

**Project settings**: go to *Properties → C/C++ Build → Settings → MCU/MPU Settings* and tick **Use float with printf from newlib-nano**. Without it, `%f`/`%g` print nothing.

---

## 3. SPI driver: worked solution

**Pins**, from the BME680 wiring diagram in the lab manual, with AF numbers from datasheet Table 22:

| Signal | Pin | Function |
|---|---|---|
| SCK  | PA5  | SPI1_SCK, AF5 |
| MISO | PA6  | SPI1_MISO, AF5 |
| MOSI | PA7  | SPI1_MOSI, AF5 |
| CS   | PD14 | plain GPIO output (idle HIGH) |

**Clock enables** (RM Table 82): `SPI1EN` is `RCC_APB2ENR` bit 12, and `SPI2EN`/`SPI3EN` are `RCC_APB1ENR1` bits 14 and 15.

**SPI clock** set by the given `CR1` value: $BR = 5 \Rightarrow f_{SCK} = \dfrac{f_{PCLK}}{2^{BR+1}} = \dfrac{48\text{ MHz}}{64} = 750\text{ kHz}$. CPOL = CPHA = 0, which is SPI mode 00 and is supported by the BME680.

## 4. Enviro app: worked solution

### 4.1 SPI page mapping → register addresses

The BME680 sends a 7-bit address plus an R/W bit (bit 7 = 1 means read). Bit 4 of register `0x73` (`spi_mem_page`) selects which half of the 256-byte map is visible:

$$
\text{SPI addr} = \text{reg} \;\&\; \texttt{0x7F},\qquad
\begin{cases}\text{page 0: reg} \in [\texttt{0x80},\texttt{0xFF}]\\ \text{page 1: reg} \in [\texttt{0x00},\texttt{0x7F}]\end{cases}
$$

| Transfer | Register(s) | Page | SPI byte |
|---|---|---|---|
| Reset | `reset` 0xE0 ← 0xB6 | 0 | `0x60` |
| Read ID | `chip_id` 0xD0 (expect 0x61) | 0 | `0x50 \| READ` |
| `par_t1` | 0xE9 (LSB), 0xEA (MSB) | 0 | `0x69 \| READ`, 2 bytes |
| `par_t2`,`par_t3` | 0x8A, 0x8B, 0x8C | 0 | `0x0A \| READ`, 3 bytes |
| `par_h1..7` | 0xE1 … 0xE8 | 0 | `0x61 \| READ`, 9 bytes |
| Oversampling | `ctrl_hum` 0x72 ← 0x01, `ctrl_meas` 0x74 ← 0x40 | 1 | `{0x72,0x01},{0x74,0x40}` |
| Trigger | `ctrl_meas` 0x74 ← 0x41 | 1 | `{0x74,0x41}` |
| Status | `meas_status_0` 0x1D, bit 7 = `new_data_0` | 1 | `0x1D \| READ` |
| Humidity | `hum_msb` 0x25, `hum_lsb` 0x26 | 1 | `0x25 \| READ`, 2 bytes |
| Temperature | `temp_msb/lsb/xlsb` 0x22–0x24 | 1 | `0x22 \| READ`, 3 bytes |

Burst reads always start at the **lowest** address, as the manual's hint says.

**Oversampling values** (datasheet §3.2.1):

$$
\texttt{ctrl\_hum} = \underbrace{001}_{\text{osrs\_h}=\times1} = \texttt{0x01},\qquad
\texttt{ctrl\_meas} = \underbrace{010}_{\text{osrs\_t}=\times2}\,\underbrace{000}_{\text{osrs\_p skip}}\,\underbrace{00}_{\text{sleep}} = \texttt{0x40}
$$

The trigger write "combines with existing settings": $\texttt{0x40}\,|\,\underbrace{01}_{\text{forced}} = \texttt{0x41}$. That matches the `0x41` given in the skeleton, which confirms the oversampling choice. `ctrl_hum` is written first because it only takes effect after a write to `ctrl_meas`.

> **Fix in `Init_Enviro()`:** after the soft reset the sensor is on page 0, but `ctrl_hum`/`ctrl_meas` (0x72/0x74) are page-1 registers. Without a page change, `SetOvsp` would write to 0xF2/0xF4, humidity oversampling would stay "skipped", and the humidity reading would be garbage. I added `SPI_Request(&Page1);` just before `SPI_Request(&SetOvsp);`. `GET_PARAMS` then switches back with `Page0`, because all calibration registers are on page 0.

### 4.2 Sensor fusion (datasheet §3.3.1 and §3.3.3)

Raw ADC values:

$$
\text{temp\_adc} = (\text{msb}\ll12)\,|\,(\text{lsb}\ll4)\,|\,(\text{xlsb}\gg4)\quad(20\text{ bit}),\qquad
\text{hum\_adc} = (\text{msb}\ll8)\,|\,\text{lsb}\quad(16\text{ bit})
$$

Temperature:

$$
\begin{aligned}
v_1 &= \left(\frac{\text{temp\_adc}}{16384} - \frac{p_{t1}}{1024}\right)p_{t2}\\
v_2 &= \left(\frac{\text{temp\_adc}}{131072} - \frac{p_{t1}}{8192}\right)^2 \left(16\,p_{t3}\right)\\
T &= \frac{v_1+v_2}{5120}\;\;[^\circ\text{C}]
\end{aligned}
$$

Humidity:

$$
\begin{aligned}
v_1 &= \text{hum\_adc} - \left(16\,p_{h1} + \frac{p_{h3}}{2}T\right)\\
v_2 &= v_1\cdot\frac{p_{h2}}{262144}\left(1 + \frac{p_{h4}}{16384}T + \frac{p_{h5}}{1048576}T^2\right)\\
RH &= v_2 + \left(\frac{p_{h6}}{16384} + \frac{p_{h7}}{2097152}T\right)v_2^2,\qquad RH \in [0,100]\;\%
\end{aligned}
$$

Signedness matters: $p_{t2}$ is `int16`, $p_{t3}, p_{h3}, p_{h4}, p_{h5}, p_{h7}$ are `int8`, and $p_{h6}$ is `uint8`. The code casts each one before use.

### 4.3 `Task_Enviro` state machine

```mermaid
stateDiagram-v2
    [*] --> WAIT_INIT : Init_Enviro()\nqueue Page0, Reset, ReadId, Page1, SetOvsp
    WAIT_INIT --> WAIT_INIT : SetOvsp.busy
    WAIT_INIT --> GET_PARAMS : !SetOvsp.busy / print ID
    GET_PARAMS --> WAIT_PARAMS : queue Page0, ParT1-4, ParH1-2
    WAIT_PARAMS --> WAIT_PARAMS : ParH2.busy
    WAIT_PARAMS --> TRIGGER_MEAS : !ParH2.busy / ProcessHumidityParameters()
    TRIGGER_MEAS --> WAIT_STATUS : queue Page1, TrigMeas, Status1-2
    WAIT_STATUS --> WAIT_STATUS : Status2.busy, or\nnew_data=0 / re-queue Status1-2
    WAIT_STATUS --> MEAS_READY : new_data=1 / queue Hum1-2, Temp1-2
    MEAS_READY --> MEAS_READY : Temp2.busy
    MEAS_READY --> TRIGGER_MEAS : !Temp2.busy / ProcessEnvData()
```

Each `WAIT_*` state polls the `busy` flag of the **last** transfer queued, because the SPI queue is FIFO.

Display format:

```
Temp: 25.1°C        "Temp: %4.1f\xDF" "C"   (0xDF = degree glyph; use ' if your LCD shows something else)
Hum:  30.2 %        "Hum:  %4.1f %%"
```

---

## 5. Motor app: worked solution

### 5.1 Pins (lab manual wiring diagram plus datasheet)

| Signal | Pin | Notes |
|---|---|---|
| AI1  | PB10 | GPIO output |
| AI2  | PB11 | GPIO output |
| STBY | PE15 | GPIO output, HIGH = driver enabled |
| PWM  | PE9  | **TIM1_CH1, AF1** → `{TIM1, 1, {GPIOE, 9}, 1}` |
| Enc A / Enc B | PB0 / PB1 | GPIO input, rising-edge interrupt (EXTI0 / EXTI1) |
| Pot  | PC0  | **ADC1_IN1** → `{ADC1, 1, {GPIOC, 0}}`, `GPIO_Mode(pin, ANALOG)` |

### 5.2 Direction (TB6612FNG truth table, STBY = H)

| AI1 | AI2 | Result |
|---|---|---|
| H | L | CW |
| L | H | CCW |
| H | H | **short brake** (the initial state in `Init_Motor`) |
| L | L | stop (coast) |

### 5.3 PWM and timer update frequency

$$
f_{PWM} = \frac{f_{SYS}}{(PSC+1)(ARR+1)} = \frac{48\,000\,000}{100\cdot240} = 2\text{ kHz},\qquad
f_{UP} = \frac{f_{PWM}}{RCR+1} = \frac{2000}{50} = 40\text{ Hz}
$$

### 5.4 `rpmScalingFactor`

Pulses per output-shaft revolution (11 PPR encoder, 34:1 gearbox, 2 encoders):

$$
PPR = 11 \times 34 \times 2 = 748
$$

$$
\text{rpmScalingFactor} = \frac{f_{UP}}{PPR}\times\frac{60\text{ s}}{1\text{ min}} = \frac{40}{748}\times60 = \boxed{3.20855614973}
$$

This matches the hidden value in the manual. The code computes it from the constants, so changing `PWM_*` keeps it correct.

### 5.5 PI controller

The controller output (CCR value) at each 25 ms sample $k$:

$$
e[k] = \frac{r[k]-m[k]}{350}(ARR+1),\qquad
u[k] = K_p\,e[k] + K_i\sum_{j\le k} e[j],\qquad K_p = 0.1\,N_p,\;\;K_i = 0.001\,N_i
$$

```mermaid
flowchart LR
    R["Desired RPM r(k)<br/>(slide pot × 350)"] --> S(("Σ"))
    M["Measured RPM m(k)<br/>pulses × 3.2086"] -- "−" --> S
    S -- "e(k)" --> KP["Kp"] --> A(("Σ"))
    S -- "e(k)" --> I["Σ e (integral)"] --> KI["Ki"] --> A
    A -- "CCR" --> PWM["TIM1 CH1 PWM"] --> MOT["Motor + 34:1 gearbox"]
    MOT -- "Enc A/B pulses" --> M
```

### 5.6 Touchpad UI

| Pad | Action | Allowed in |
|---|---|---|
| 1 / 4 | `direction = CW / CCW`, then `MotorDirection(direction)` | any mode |
| 7 / 8 / 9 | `loopMode = OL / CL / CLT` (also clears the integral) | any mode |
| 2 / 5 | `Np++` / `Np--` (never < 0) | **CLT only** |
| 3 / 6 | `Ni++` / `Ni--` (never < 0) | **CLT only** |
| 0 | `Np = Ni = 0` (motor stops) | **CLT only** |

```
 OL      40 %       CL     200 RPM      Kp:0.5   200 RPM
CCW     140 RPM    CCW     140 RPM      Ki:0.001 109 RPM
```

### 5.7 Tuning procedure (for the demo)

1. Press **9** (CLT), then **0**. Kp and Ki are now 0 and the motor stops.
2. Set the slide pot to about **200 RPM**.
3. Raise **Kp** with pad 2 until the motor audibly oscillates.
4. Halve Kp with pad 5. The oscillation stops, but the speed settles well below the target (steady-state error).
5. Raise **Ki** with pad 3 until the error disappears and the response is quick without overshoot.
6. Write the final $N_p$ and $N_i$ into the defaults in `motor.c` (`int Np = …; int Ni = …;`).

Why it works: P alone gives a steady-state error because $u = K_p e$ needs $e \neq 0$ to produce any drive. The integral keeps accumulating until $e = 0$. Too much gain adds phase lag and the loop oscillates.

---

## Handout bugs fixed in `timer.c`

| Original | Problem | Fixed |
|---|---|---|
| `if (tn == TIM1)` / `(tn == TIM8)` | compares a timer **number** with a register **pointer**, so it is never true; TIM1 then falls into the `1 << -1` branch | `tn == 1` / `tn == 8` |
| `RCC->APB1ENR1 \|= 1 << (tn) - 2);` | unbalanced parenthesis, so it doesn't compile | `1 << (tn - 2)` |
| `fp = callbacks[i-1][j];` | `i` is undeclared, so it doesn't compile | `callbacks[tn-1][j]` |

## Verification

- **Cross-compile**: `clang --target=arm-none-eabi -mcpu=cortex-m33 -mfloat-abi=hard -mfpu=fpv5-sp-d16 -Wall -Wextra` against ST's `stm32l552xx.h`. All five sources compile. This confirms every register and IRQ name (`RCC_APB2ENR_SPI1EN`, `RCC_APB1ENR1_SPI2EN`, `ADC12_COMMON_NS`, `TIM1_UP_IRQn`, …).
- **BME680 math**: I built raw register bytes on the host and ran them through `ProcessHumidityParameters()`, `CalcTemperature()` and `CalcHumidity()`. The results were compared with Bosch's integer reference formulas:

  | temp_adc | hum_adc | T (float) | T (Bosch int) | RH (float) | RH (Bosch int) |
  |---|---|---|---|---|---|
  | 470000 | 18000 | 16.282 °C | 16.28 °C | 24.978 % | 24.973 % |
  | 500000 | 22000 | 25.740 °C | 25.74 °C | 48.686 % | 48.678 % |
  | 520000 | 26000 | 32.046 °C | 32.05 °C | 76.268 % | 76.245 % |

- **Display strings**: rendered on the host; they match the manual's sample screens.
- **Not verified**: anything on the actual board. Hardware testing is still needed.

## Troubleshooting

- **`ADC_Read()` never returns.** The ADC voltage regulator needs about 20 µs before `ADEN`. Add a short delay between `ADVREGEN` and `ADEN` in `ADC_Enable()`.
- **Speed always reads 0.** Check that the `GPIO_Callback` edge constant really means rising edge in your driver. Also check whether your encoders need the internal pull-ups enabled.
- **Stray character at the end of a line after switching modes.** If your `DisplayPrint` doesn't blank the rest of the line, pad the format strings to 16 characters.
- **"Read ID: 0" or "ff".** Check the PA5/PA6/PA7 AF5 setup and that PD14 is a push-pull output idling HIGH.
