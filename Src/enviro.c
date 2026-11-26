// Environmental monitor app

#include "enviro.h"

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

#include "spi.h"
#include "display.h"
#include "touchpad.h"
#include "systick.h"

static enum {WAIT_INIT, GET_PARAMS, WAIT_PARAMS,
             TRIGGER_MEAS, WAIT_STATUS, MEAS_READY } state;

#define READ  0x80

// --------------------------------------------------------
// SPI Transfers
// --------------------------------------------------------
//
// BME680 in SPI mode uses a 7-bit address + R/W bit (bit 7: 1 = read).
// The 256-byte register map is split into two 128-byte pages, selected by
// spi_mem_page (bit 4 of register 0x73):
//
//   Page 0 (spi_mem_page = 0): registers 0x80..0xFF -> SPI address = reg & 0x7F
//   Page 1 (spi_mem_page = 1): registers 0x00..0x7F -> SPI address = reg
//
// e.g. chip_id is register 0xD0 (page 0) -> SPI address 0xD0 & 0x7F = 0x50

// Environmental sensor write
typedef struct {
    uint8_t   ctrl;  // Write command (RW=0) and 7-bit address
    uint8_t   data;  // Write data byte
} EnvWrite_t;

////////////////////////////////
// Initialization

// Select Page 1 (addr 0x00..0x7F)
static const EnvWrite_t txPage1 = {0x73, 0x10};
static SPI_Xfer_t Page1 = {&EnvSPI, TX, (void *)&txPage1, 2, 1};

// Select Page 0 (addr 0x80..0xFF)
static const EnvWrite_t txPage0 = {0x73, 0x00};
static SPI_Xfer_t Page0 = {&EnvSPI, TX, (void *)&txPage0, 2, 1};

// Reset sensor
// Refer to datasheet 5.3.1.5 and Table 20
// reset = register 0xE0 (page 0) -> SPI 0x60, write 0xB6 to soft-reset
static const EnvWrite_t txResetSensor = {0x60, 0xB6};
static SPI_Xfer_t ResetSensor = {&EnvSPI, TX, (void *)&txResetSensor, 2, 1};

// Read ID
// Refer to datasheet 5.3.1.6 and Table 20
// chip_id = register 0xD0 (page 0) -> SPI 0x50, expected value 0x61
static uint8_t rxId[1];
static const EnvWrite_t txIdAddr = {0x50|READ};
static SPI_Xfer_t ReadId1 = {&EnvSPI, TX, (void *)&txIdAddr, 1, 0};
static SPI_Xfer_t ReadId2 = {&EnvSPI, RX, (void *)&rxId[0], 1, 1};

// Configure oversampling (temperature and humidity)
// Refer to datasheet 3.2.1 and Table 20  (Page 1)
//   ctrl_hum  (0x72): osrs_h<2:0> = 0b001             -> humidity x1     -> 0x01
//   ctrl_meas (0x74): osrs_t<7:5> = 0b010 (x2),
//                     osrs_p<4:2> = 0b000 (skipped),
//                     mode<1:0>   = 0b00  (sleep)     -> 0b010_000_00    -> 0x40
// ctrl_hum only takes effect after a write to ctrl_meas, so it is written first.
static const EnvWrite_t txOvsp[2] = {{0x72, 0x01}, {0x74, 0x40}};
static SPI_Xfer_t SetOvsp = {&EnvSPI, TX, (void *)&txOvsp[0], 4, 1};

////////////////////////////////
// Get Calibration Parameters (temperature)
// Refer to datasheet Table 11
//   par_t1: 0xE9 (LSB) / 0xEA (MSB)  unsigned 16-bit
//   par_t2: 0x8A (LSB) / 0x8B (MSB)  signed   16-bit
//   par_t3: 0x8C                     signed    8-bit

static uint16_t par_t[3];

// Burst read of par_t1 starting at the LOWEST address 0xE9 -> SPI 0x69
static const EnvWrite_t txParTAddr1 = {0x69|READ};  // Page 0
static SPI_Xfer_t ParT1 = {&EnvSPI, TX, (void *)&txParTAddr1, 1, 0};
static SPI_Xfer_t ParT2 = {&EnvSPI, RX, (void *)&par_t[0], 2, 1};

// Burst read of par_t2 + par_t3 starting at 0x8A -> SPI 0x0A
// (3 bytes land in par_t[1] (LSB, MSB) and the low byte of par_t[2])
static const EnvWrite_t txParTAddr2 = {0x0A|READ};  // Page 0
static SPI_Xfer_t ParT3 = {&EnvSPI, TX, (void *)&txParTAddr2, 1, 0};
static SPI_Xfer_t ParT4 = {&EnvSPI, RX, (void *)&par_t[1], 3, 1};

////////////////////////////////
// Get Calibration Parameters (humidity)
// Refer to datasheet Table 13
//   0xE1..0xE8 hold par_h1..par_h7 -> burst read from 0xE1 -> SPI 0x61

static uint16_t par_h[8];

static uint8_t rx_buffer_hum[9];
static const EnvWrite_t txParHAddr = {0x61|READ};  // Page 0
static SPI_Xfer_t ParH1 = {&EnvSPI, TX, (void *)&txParHAddr, 1, 0};
static SPI_Xfer_t ParH2 = {&EnvSPI, RX, (void *)&rx_buffer_hum[0], 9, 1};

void ProcessHumidityParameters (void) {
    // Byte 1 split and combined with bytes 0 and 2
    // Refer to datasheet Table 13
    par_h[0] = (rx_buffer_hum[2] << 4) | (rx_buffer_hum[1] & 0x0F);
    par_h[1] = (rx_buffer_hum[0] << 4) | ((rx_buffer_hum[1] & 0xF0) >> 4);

    // Remaining bytes assigned 1:1
    for (uint8_t i=0; i<5; i++) {
        par_h[2+i] = rx_buffer_hum[3+i];
    }
}

////////////////////////////////
// Measurement

// Trigger measurement
// Refer to datasheet 3.2.1, step 8 (combine with existing settings!)
// ctrl_meas (0x74) = osrs_t x2 (0x40) | forced mode 0b01 -> 0x41
static const EnvWrite_t txTrigMeasAddr = {0x74, 0x41};  // Page 1
static SPI_Xfer_t TrigMeas = {&EnvSPI, TX, (void *)&txTrigMeasAddr, 2, 1};

// Check Status
// Refer to datasheet 5.3.5.1 and Table 20
// meas_status_0 = 0x1D; bit 7 = new_data_0
static uint8_t status;
static const EnvWrite_t txStatusAddr = {0x1D|READ};  // Page 1
static SPI_Xfer_t Status1 = {&EnvSPI, TX, (void *)&txStatusAddr, 1, 0};
static SPI_Xfer_t Status2 = {&EnvSPI, RX, (void *)&status, 1, 1};

// Read Humidity
// Refer to datasheet 5.3.4.3 and Table 20
// hum_msb = 0x25, hum_lsb = 0x26 -> burst read from 0x25
static uint8_t humidityData[2];
static const EnvWrite_t txHumAddr = {0x25|READ};  // Page 1
static SPI_Xfer_t Hum1 = {&EnvSPI, TX, (void *)&txHumAddr, 1, 0};
static SPI_Xfer_t Hum2 = {&EnvSPI, RX, (void *)&humidityData, 2, 1};

// Read Temperature
// Refer to datasheet 5.3.4.2 and Table 20
// temp_msb = 0x22, temp_lsb = 0x23, temp_xlsb = 0x24 -> burst read from 0x22
static uint8_t tempData[3];
static const EnvWrite_t txTempAddr = {0x22|READ};  // Page 1
static SPI_Xfer_t Temp1 = {&EnvSPI, TX, (void *)&txTempAddr, 1, 0};
static SPI_Xfer_t Temp2 = {&EnvSPI, RX, (void *)&tempData, 3, 1};

// --------------------------------------------------------
// Calculations and display
// --------------------------------------------------------

static double CalcTemperature() {
    uint32_t temp_adc;
    double var1, var2, t_fine, temp_comp;

    // Calibration parameters with their proper signedness (Table 11)
    double par_t1 = (double)par_t[0];            // unsigned 16-bit
    double par_t2 = (double)(int16_t)par_t[1];   // signed 16-bit
    double par_t3 = (double)(int8_t)par_t[2];    // signed 8-bit

    // Refer to datasheet 3.3.1 and Table 11
    // 20-bit ADC value: temp_msb<7:0> | temp_lsb<7:0> | temp_xlsb<7:4>
    temp_adc = ((uint32_t)tempData[0] << 12)
             | ((uint32_t)tempData[1] << 4)
             | ((uint32_t)tempData[2] >> 4);

    var1 = (((double)temp_adc / 16384.0) - (par_t1 / 1024.0)) * par_t2;
    var2 = ((((double)temp_adc / 131072.0) - (par_t1 / 8192.0)) *
            (((double)temp_adc / 131072.0) - (par_t1 / 8192.0))) * (par_t3 * 16.0);
    t_fine = var1 + var2;
    temp_comp = t_fine / 5120.0;  // degrees Celsius

    return temp_comp;
}

static double CalcHumidity(double temp_comp) {
    uint16_t hum_adc;
    double var1, var2, var3, var4, hum_comp;

    // Calibration parameters with their proper signedness (Table 13)
    double par_h1 = (double)par_h[0];            // unsigned 12-bit
    double par_h2 = (double)par_h[1];            // unsigned 12-bit
    double par_h3 = (double)(int8_t)par_h[2];    // signed 8-bit
    double par_h4 = (double)(int8_t)par_h[3];    // signed 8-bit
    double par_h5 = (double)(int8_t)par_h[4];    // signed 8-bit
    double par_h6 = (double)(uint8_t)par_h[5];   // unsigned 8-bit
    double par_h7 = (double)(int8_t)par_h[6];    // signed 8-bit

    // Refer to datasheet 3.3.3 and Table 13
    // 16-bit ADC value: hum_msb<7:0> | hum_lsb<7:0>
    hum_adc = ((uint16_t)humidityData[0] << 8) | humidityData[1];

    var1 = (double)hum_adc - ((par_h1 * 16.0) + ((par_h3 / 2.0) * temp_comp));
    var2 = var1 * ((par_h2 / 262144.0) * (1.0 + ((par_h4 / 16384.0) * temp_comp) +
                   ((par_h5 / 1048576.0) * temp_comp * temp_comp)));
    var3 = par_h6 / 16384.0;
    var4 = par_h7 / 2097152.0;
    hum_comp = var2 + ((var3 + (var4 * temp_comp)) * var2 * var2);

    // Relative humidity is physically limited to 0..100 %
    if (hum_comp > 100.0)
        hum_comp = 100.0;
    else if (hum_comp < 0.0)
        hum_comp = 0.0;

    return hum_comp;
}

static void ProcessEnvData (void) {
    double temperature;
    double humidity;
    temperature = CalcTemperature();
    humidity = CalcHumidity(temperature);

    // Display temperature and relative humidity to 1 decimal place with units
    // Refer to the Lab Manual section on User Interface
    //   "Temp: 25.1°C"
    //   "Hum:  30.2 %"
    // 0xDF is the degree symbol in the HD44780-style character ROM.  The string
    // is split ("\xDF" "C") so the compiler does not read "\xDFC" as one escape.
    DisplayPrint(ENVIRO, 0, "Temp: %4.1f\xDF" "C", temperature);
    DisplayPrint(ENVIRO, 1, "Hum:  %4.1f %%", humidity);
}

// --------------------------------------------------------
// Initialization procedure
// --------------------------------------------------------

void Init_Enviro (void) {

    FPU_Enable();

    SPI_Enable(EnvSPI);

    //Initialize Humidity/Temperature Sensor
    SPI_Request(&Page0);        // reset/chip_id live in page 0
    SPI_Request(&ResetSensor);
    SPI_Request(&ReadId1);
    SPI_Request(&ReadId2);
    SPI_Request(&Page1);        // ctrl_hum/ctrl_meas (0x72/0x74) live in page 1
    SPI_Request(&SetOvsp);
    state = WAIT_INIT;
}

// --------------------------------------------------------
// Task state machine
// --------------------------------------------------------

void Task_Enviro (void) {
    switch (state) {

    case WAIT_INIT:
        // Wait for initialization to complete
        if (!SetOvsp.busy) {
            printf("Read ID: %x\n",rxId[0]);
            if (rxId[0] != 0x61) {
                printf("ERROR: Read ID incorrect!\n");
            }
            state = GET_PARAMS;
         }
         break;

    case GET_PARAMS:
        // Get calibration parameters for temperature and humidity
        // Refer to SPI transfers above
        // All calibration registers are in page 0 (0x8A..0xEA)
        SPI_Request(&Page0);
        SPI_Request(&ParT1);    // par_t1
        SPI_Request(&ParT2);
        SPI_Request(&ParT3);    // par_t2, par_t3
        SPI_Request(&ParT4);
        SPI_Request(&ParH1);    // par_h1..par_h7
        SPI_Request(&ParH2);    // last in queue -> WAIT_PARAMS polls ParH2.busy
        state = WAIT_PARAMS;
        break;

    case WAIT_PARAMS:
        // Wait for reads to complete
        if (!ParH2.busy) {
            // Temperature parameters saved in place
            // Humidity parameters require some processing
            ProcessHumidityParameters();
            state = TRIGGER_MEAS;
        }
        break;

    case TRIGGER_MEAS:
        // Trigger humidity and temperature measurement
        SPI_Request(&Page1);
        SPI_Request(&TrigMeas);
        SPI_Request(&Status1);
        SPI_Request(&Status2);
        state = WAIT_STATUS;
        break;

    case WAIT_STATUS:
        // Wait for status to show complete
        if (!(Status2.busy)) {
            if (status & 0x80) {
                // Read humidity and temperature
                // Refer to SPI transfers above
                SPI_Request(&Hum1);
                SPI_Request(&Hum2);
                SPI_Request(&Temp1);
                SPI_Request(&Temp2);  // last in queue -> MEAS_READY polls Temp2.busy
                state = MEAS_READY;
                break;
            }
            else {
                // Read status again
                SPI_Request(&Status1);
                SPI_Request(&Status2);
            }
        }
        break;

    case MEAS_READY:
        // Wait for reads to complete
        if (!Temp2.busy) {
            ProcessEnvData();      // Calculate temperature and humidity
            state = TRIGGER_MEAS;  // Start the next measurement
        }
        break;
    }
}
