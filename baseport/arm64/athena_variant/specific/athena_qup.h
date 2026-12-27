// SPDX-License-Identifier: Apache-2.0
// athena_qup.h -- internal helpers shared by the KEY2 (athena) input drivers: BLSP QUP v2 I2C in FIFO/Tag2 mode
// (qcom,i2c-msm-v2, NOT GENI and NOT the older 1-byte-tag QUP) and SDM660 TLMM GPIO access (per-tile base offsets).
#ifndef ATHENA_QUP_H
#define ATHENA_QUP_H

// Return codes of the QUP helpers (0 = success):
enum EAthenaQupErr {
	EQupOk = 0,
	EQupNack = -101,		// slave did not ACK (unpowered or absent)
	EQupBusErr = -102,		// bus error / arbitration lost / failed / invalid tag / over-under run
	EQupTimeout = -103,		// bounded wait expired
	EQupStateErr = -104		// QUP state machine or FIFO size mismatch
};

// Bring up a BLSP1 QUP I2C bus at 400 kHz (19.2 MHz XO core clock, divider fs_div=28/ht_div=14):
// votes BLSP1 AHB clock, programs and enables the QUP I2C apps RCG + CBCR, muxes SDA/SCL TLMM pins to aI2cFunc,
// and initializes the QUP core for Tag v2 FIFO mode. Logs raw register readbacks; returns EQupOk or negative code.
int AthenaQupBusInit(unsigned int aQupPhys, unsigned int aRcgOff, unsigned int aCbcrOff,
		     unsigned int aSdaPin, unsigned int aSclPin, unsigned int aI2cFunc);

// Pure I2C write of aLen bytes (1..24).
int AthenaQupWrite(unsigned int aQupPhys, unsigned int aAddr7, const unsigned char* aBuf, int aLen);

// I2C register write + repeated-START read (no STOP between write and read): aWBuf is the 1-byte register address
// (aWLen == 1; for aRLen exceeding one FIFO chunk the helper advances aWBuf[0] per chunk, so keep within one 256 B
// page). aRLen may be 0 for a pure write (calls AthenaQupWrite).
int AthenaQupWriteRead(unsigned int aQupPhys, unsigned int aAddr7,
		       const unsigned char* aWBuf, int aWLen,
		       unsigned char* aRBuf, int aRLen);

// Last raw QUP diagnostics from the most recent failed transfer (for bring-up logging).
unsigned int AthenaQupLastDiag(unsigned int aQupPhys, int aWhich);
void AthenaQupLastRxDiag(unsigned int aQupPhys, unsigned int* aW, unsigned int* aInfo);	// aWhich: 0=I2C_STATUS, 1=OPERATIONAL, 2=ERROR_FLAGS, 3=IO_MODES/FIFO info
unsigned int AthenaQupReadReg(unsigned int aQupPhys, unsigned int aRegOff);	// raw register read for on-screen diagnostics

// Set the I2C master clock divider word written after each reset->run transition (default 0x0f0e001c = 400 kHz;
// 100 kHz = (3<<24)|(3<<26)|(62<<16)|124 = 0x0f3e007c). Applies on the next transfer.
void AthenaQupSetClkCtl(unsigned int aQupPhys, unsigned int aClkCtl);

// SDM660 TLMM GPIO helpers. CTL bits: pull [1:0] (0 none, 3 up), func [5:2], drv [8:6], OE [9] (1 = output).
// IO bits: in [0], out [1].
unsigned int AthenaGpioGetCtl(unsigned int aPin);
void AthenaGpioSetCtl(unsigned int aPin, unsigned int aCtl);
int AthenaGpioRead(unsigned int aPin);		// 0/1 input level, or -1 for unknown pin
void AthenaGpioWriteOut(unsigned int aPin, int aHigh);	// sets IO output value then drives with OE

#endif
