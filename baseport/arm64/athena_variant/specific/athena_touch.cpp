// SPDX-License-Identifier: Apache-2.0
//
// athena_touch.cpp -- BlackBerry KEY2 (athena) screen touchscreen: Synaptics DSX RMI4 at I2C 0x70 on BLSP1 QUP4
// (0x0c178000, SDA gpio14 / SCL gpio15, NORTH tile, mux func 2, 400 kHz QUP Tag2 FIFO). Proven on this unit by the P0
// capture: input3 "synaptics_dsx_2" on bus 4 address 0070 (DTB focaltech@0x38 is an alternative SKU, not populated).
// GPIO policy (verified against DTB):
//   irq-gpio   = gpio 67 (NORTH): input with pull-up, polled (no GIC IRQ bound).
//   reset-gpio = gpio 53: SHARED with oem,disp-rst-n-gpio and qcom,platform-reset-gpio of the DSI LCD panel!
//                NEVER touch gpio 53 (driving it low would reset the panel and blank ABL's continuous-splash scanout).
//                The controller is already powered and out of reset from Android/ABL; we only probe it over I2C.
// RMI4 flow: page select via reg 0xff, PDT scan per KEY2 synaptics_dsx_2.7 (PDT_START=0xe9, PDT_END=0xd0, loop
// addr > 0xd0 step -6, i.e. only 0xe9/0xe3/0xdd/0xd7/0xd1; skip intr_src_count==0) for F01 (0x01) and F12 (0x12), then
// verbatim vendor synaptics_dsx_2.7 f12_init geometry + report format setup (synaptics_dsx_core.c lines 2695-2965):
//   query_5->data read as ONE min(size_of_query5,9)-byte burst at query_base+5 (live LOS bus 4: size=0x0a, 9-byte burst
//   29 00 8f d4 1e 08 00 40 38). data[0]=struct size byte, data[1]=ctrl0..7 (f12_find_sub p_index=reg/8+1).
//   ctrl_8_offset = popcount(ctrl0..7); ctrl_20_offset = ctrl_8_offset + popcount(ctrl8..19) (NOT ctrl8..15!);
//   ctrl_23_offset = ctrl_20_offset + popcount(ctrl20..22); ctrl_28_offset = ctrl_23_offset + popcount(ctrl23..27);
//   ctrl_31_offset = ctrl_28_offset + popcount(ctrl28..30). KEY2 ground truth: c8=0, c20=6, c23=8, c28=12, c31=13.
//   size_of_query8 at query+7 (2-byte burst byte 0 -> 5), query_8 5-byte burst at query+8 -> 07 12 80 00 00,
//   data1_offset = q8[1] & 1 = 0. ctrl_23 burst at ctrl+8 -> 01 0a (finger_enable=1, max_reported_objects=10).
//   Vendor f12_set_enables writes report_enable=0xFF to ctrl_base+ctrl_28_offset (0x14+12=0x20), then finger records
//   are 8-byte {status,x_lsb,x_msb,y_lsb,y_msb,z,wx,wy} bursts from data_base+data1_offset (LOS f12_abs_report 0xa29dec).
//   Multi-byte bursts are used for geometry AND finger data: 1-byte RmiRead transfers return wrong non-byte-0 bytes on
//   this touch link, which corrupted ry (->16453 clamped to bottom row 1619, hiding all trace dots on one line).
//   Size/id reads (query+4, query+7, F01 mfg) use 2-byte bursts taking byte 0. All bursts <=20 B are unsplit in QUP.
#include <kernel/kern_priv.h>
#include "board.h"
#include "athena_qup.h"
#include "a64_device.h"

extern "C" void A64_P4Status(int aSlot, const char* aText, unsigned aColor);

namespace
	{
	void TouchPollDfcFn(TAny*);
	void TouchBringUpDfcFn(TAny*);
	const unsigned int KQupPhys = 0x0c178000, KRcgOff = 0x1f020, KCbcrOff = 0x1f008;
	const unsigned int KSdaPin = 14, KSclPin = 15, KI2cFunc = 2;
	const TUint KRmiAddr = 0x70, KAttnPin = 67;
	const TInt KPollMs = 15, KMaxFingers = 5, KPacket = 128;
	// Orientation knobs: set from the corner test if an axis is off (DTB has no swap-axes/x-flip/y-flip on 0x70).
	const TBool KFlipX = EFalse, KFlipY = EFalse, KSwapXY = EFalse;

	TDynamicDfcQue* TouchQ = NULL;
	volatile TBool Polling = EFalse, BringUpDone = EFalse;
	TInt TouchErrors = 0, TouchDropped = 0, TouchLogged = 0, TouchErrStreak = 0;
	TInt MaxX = 1079, MaxY = 1619;							// sensor range: LOS ground truth (getevent sensor_max_x/y)
	TUint32 Data1Off;										// byte offset of F12 data register 1 within its data packet
	TBool UseBurst = EFalse;								// 8-byte finger burst reads enabled only if RD8 self-test passes
	TInt LastRawX = 0, LastRawY = 0, LiveScrX = 0, LiveScrY = 0;
	volatile TInt TouchPollCount = 0;
	TUint8 LastT0 = 0;
	TUint8 F0Bytes[5] = {0, 0, 0, 0, 0};					// latest finger-0 bytes 0..4 (always from f==0, never clobbered by f>0)
	TInt ReadMx = 0, ReadMy = 0, WedgeFlag = 0, C28WriteR = 0, BurstPidMism = 0, S5Byte = 0;
	TInt Fingers = 5;										// objects read per poll (1..KMaxFingers)
	TInt RmiPage = -1;										// page register's last known value
	TBool Down[KMaxFingers] = {EFalse, EFalse, EFalse, EFalse, EFalse};
	TInt LastX[KMaxFingers], LastY[KMaxFingers];
	TInt F01CtrlWriteR = 0;

	struct SFn { TUint8 iQuery, iCtrl, iData; TBool iFound; };
	SFn F01 = {0, 0, 0, EFalse}, F12 = {0, 0, 0, EFalse};
	TInt PdtMatch = 0, F12Slot = 0;

	TDfc PollDfc(TouchPollDfcFn, NULL, 1);
	TDfc BringUpDfc(TouchBringUpDfcFn, NULL, 1);
	void PollTimerFn(TAny*) { PollDfc.Add(); }
	NTimer PollTimer(PollTimerFn, NULL);

	TInt RmiSetPage(TUint aAddr)
		{
		TInt page = (aAddr >> 8) & 0xff;
		if (page == RmiPage)
			return KErrNone;
		TUint8 w[2] = {0xff, (TUint8)page};
		TInt r = AthenaQupWrite(KQupPhys, KRmiAddr, w, 2);
		RmiPage = (r == EQupOk) ? page : -1;
		return r == EQupOk ? KErrNone : r;
		}

	TInt RmiRead(TUint aAddr, TUint8* aBuf, TInt aLen)
		{
		TInt r = RmiSetPage(aAddr);
		if (r != KErrNone)
			return r;
		TUint8 a = (TUint8)aAddr;
		r = AthenaQupWriteRead(KQupPhys, KRmiAddr, &a, 1, aBuf, aLen);
		if (r != EQupOk)
			{
			RmiPage = -1;
			return r;
			}
		return KErrNone;
		}

	TInt RmiWrite(TUint aAddr, const TUint8* aData, TInt aLen)
		{
		TInt r = RmiSetPage(aAddr);
		if (r != KErrNone)
			return r;
		if (aLen < 0 || aLen > 7)
			return KErrArgument;
		TUint8 w[8];
		w[0] = (TUint8)aAddr;
		memcpy(w + 1, aData, aLen);
		r = AthenaQupWrite(KQupPhys, KRmiAddr, w, aLen + 1);
		if (r != EQupOk)
			{
			RmiPage = -1;
			return r;
			}
		return KErrNone;
		}

	// Presence bit for control register k in query_5->data (vendor f12_find_sub: p_index = reg/8 + 1, bit = reg%8,
	// and struct synaptics_rmi4_f12_query_5 data[0]=struct size byte, data[1]=ctrl0..7, data[2]=ctrl8..15, ...).
	TUint8 Q5CtrlPresent(const TUint8* aQ5, TInt aK)
		{
		if (aK < 0 || aK >= 64) return 0;
		return (TUint8)((aQ5[1 + aK / 8] >> (aK % 8)) & 1);
		}

	TInt SumCtrlBits(const TUint8* aQ5, TInt aFrom, TInt aToExcl)
		{
		TInt s = 0;
		for (TInt k = aFrom; k < aToExcl; ++k) s += Q5CtrlPresent(aQ5, k);
		return s;
		}

	// Direct F12 setup following vendor synaptics_dsx_2.7 f12_init + f12_set_enables (synaptics_dsx_core.c).
	// Uses vendor multi-byte burst reads (all lengths <= 20 so QUP issues ONE unsplit TransferOne, rx <= 22 <= 32 FIFO).
	TInt RmiSetup()
		{
		UseBurst = ETrue;
		TUint8 q0b[2] = {0, 0};
		TInt r = RmiRead(F12.iQuery, q0b, 2);
		TUint8 q0 = q0b[0];
		if (r != KErrNone || !(q0 & 1))
			{
			Kern::Printf("[touch] F12 query0 %02x r=%d: no register descriptors", q0, r);
			return KErrNotSupported;
			}

		// Slot 4: F01 manufacturer_id (vendor requires 1) via 2-byte burst byte 0; product_id byte 0 from 10-byte burst.
		TUint8 mfgB[2] = {0, 0}, pidB[10] = {0};
		TInt rMfg = RmiRead(F01.iQuery, mfgB, 2);
		TUint8 mfg = mfgB[0];
		TInt rPidB = RmiRead(F01.iQuery + 11, pidB, 10);
		// size_of_query5 at query+4 (2-byte burst byte 0; verified on LOS 0x52 r2 -> 0a 29).
		TUint8 s5b[2] = {0, 0};
		RmiRead(F12.iQuery + 4, s5b, 2);
		TUint8 s5 = s5b[0];
		S5Byte = s5;
		{
		TBuf8<128> b4;
		A64Device_Format(b4, "F01 m=%02x s5=%02x pid0=%02x", mfg, s5, pidB[0]);
		b4.Append((TUint8)0);
		A64_P4Status(4, (const char*)b4.Ptr(),
			(mfg == 1 && rMfg == KErrNone && rPidB == KErrNone) ? 0xFF60FF90u : 0xFFFFD020u);
		}

		// Vendor query_5 (lines 2695-2720): ONE burst of min(s5,9) bytes at query+5, zero-padded beyond q5Len.
		TUint8 q5[9] = {0, 0, 0, 0, 0, 0, 0, 0, 0};
		TInt q5Len = s5 > 9 ? 9 : s5;
		TInt rq5 = q5Len > 0 ? RmiRead(F12.iQuery + 5, q5, q5Len) : (TInt)KErrArgument;

		// Vendor control register offset chain (lines 2713-2751): ctrl_20 sums ctrl8..19 (NOT ctrl8..15).
		TInt ctrl8Off = SumCtrlBits(q5, 0, 8);								// lines 2713-2720
		TInt ctrl20Off = ctrl8Off + SumCtrlBits(q5, 8, 20);				// lines 2722-2734 (ctrl8..ctrl19)
		TInt ctrl23Off = ctrl20Off + SumCtrlBits(q5, 20, 23);				// lines 2736-2740
		TInt ctrl28Off = ctrl23Off + SumCtrlBits(q5, 23, 28);				// lines 2741-2746
		TInt ctrl31Off = ctrl28Off + SumCtrlBits(q5, 28, 31);				// lines 2748-2751

		// Vendor query_8 (lines 2811-2830): size_of_query8 at query+7 (2-byte burst byte 0), ONE burst at query+8 (clamped 5).
		TUint8 s8b[2] = {0, 0};
		RmiRead(F12.iQuery + 7, s8b, 2);
		TUint8 s8 = s8b[0], q8[5] = {0, 0, 0, 0, 0};
		TInt q8Len = s8 > 5 ? 5 : s8;
		if (q8Len > 0) RmiRead(F12.iQuery + 8, q8, q8Len);
		Data1Off = q8Len >= 2 ? (q8[1] & 1) : 0;		// query_8->data0_is_present (line 2830)

		// Vendor ctrl_23 burst: byte 0 = finger_enable, byte 1 = max_reported_objects (lines 2801-2805).
		TUint8 c23[5] = {0, 0, 0, 0, 0};
		RmiRead(F12.iCtrl + (TUint)ctrl23Off, c23, 5);
		Fingers = (c23[1] >= 1 && c23[1] <= 10) ? c23[1] : KMaxFingers;

		// Vendor f12_set_enables (lines 2489-2505, 2914-2923): report_enable = 0xff written to ctrl_28 (KEY2 ctrl+12 = 0x20).
		TUint8 reportEn = 0xFF;
		C28WriteR = RmiWrite(F12.iCtrl + (TUint)ctrl28Off, &reportEn, 1);

		// Vendor max x/y (lines 2927-2965): ctrl_8 14-byte burst if ctrl8_is_present else ctrl_31 (wedge sensor).
		WedgeFlag = (q5[2] & 1) ? 0 : 1;
		TUint8 cm[14];
		memset(cm, 0, sizeof(cm));
		TInt maxOff = WedgeFlag ? ctrl31Off : ctrl8Off;
		TInt rcm = RmiRead(F12.iCtrl + (TUint)maxOff, cm, 14);
		ReadMx = cm[0] | (cm[1] << 8);
		ReadMy = cm[2] | (cm[3] << 8);
		TBool rangeOk = EFalse;
		if (rcm == KErrNone && ReadMx >= 500 && ReadMx <= 6000 && ReadMy >= 500 && ReadMy <= 6000)
			{
			MaxX = ReadMx;
			MaxY = ReadMy;
			rangeOk = ETrue;
			}
		else
			{
			MaxX = 1079;		// LOS ground truth (sensor_max_x=1079, sensor_max_y=1619)
			MaxY = 1619;
			}

		{
		TBuf8<128> b7;
		A64Device_Format(b7, "c8=%d c23=%d c28=%d d1=%d nf=%d", ctrl8Off, ctrl23Off, ctrl28Off, (TInt)Data1Off, (TInt)c23[1]);
		b7.Append((TUint8)0);
		TBool offOk = (rq5 == KErrNone && c23[1] >= 1 && c23[1] <= 10 && ctrl28Off > 0);
		A64_P4Status(7, (const char*)b7.Ptr(), offOk ? 0xFF60FF90u : 0xFFFFD020u);
		}
		{
		TBuf8<128> b8;
		A64Device_Format(b8, "mx=%d my=%d ok=%d w=%d w28=%d", ReadMx, ReadMy, rangeOk ? 1 : 0, WedgeFlag, C28WriteR);
		b8.Append((TUint8)0);
		A64_P4Status(8, (const char*)b8.Ptr(), (rangeOk && C28WriteR == KErrNone) ? 0xFF60FF90u : 0xFFFFD020u);
		}
		{
		TBuf8<128> b11;
		A64Device_Format(b11, "q5 %02x %02x %02x %02x | q8 %02x %02x", q5[0], q5[1], q5[2], q5[3], q8[0], q8[1]);
		b11.Append((TUint8)0);
		A64_P4Status(11, (const char*)b11.Ptr(), 0xFF80D8FFu);
		}

		// F01 device control: NO_SLEEP_ON (1<<2) + CONFIGURED (1<<7), awake (bits 0-1 clear), matching vendor lines 114-116.
		TUint8 c[2] = {0, 0}, cOrig[2] = {0, 0};
		TInt rc = RmiRead(F01.iCtrl, cOrig, 2);
		c[0] = cOrig[0]; c[1] = cOrig[1];
		if (rc == KErrNone)
			{
			c[0] = (TUint8)((c[0] & ~3) | (1 << 2) | (1 << 7));
			c[1] |= 0x02;
			F01CtrlWriteR = RmiWrite(F01.iCtrl, c, 2);
			}
		else
			F01CtrlWriteR = rc;

		Kern::Printf("[touch] F12 burst geom q5=%02x %02x %02x %02x c8=%d c20=%d c23=%d c28=%d c31=%d w=%d mx=%d my=%d ok=%d d1=%d nf=%d w28=%d mfg=%02x",
			q5[0], q5[1], q5[2], q5[3], ctrl8Off, ctrl20Off, ctrl23Off, ctrl28Off, ctrl31Off, WedgeFlag, ReadMx, ReadMy,
			rangeOk ? 1 : 0, (TInt)Data1Off, (TInt)c23[1], C28WriteR, mfg);
		return KErrNone;
		}

	// On-screen touch indicator through the framebuffer IO mapping (redrawn every 300 ms by A64_P4TouchOverlay so
	// EWSRV white window repaints never erase it). Bottom-right box with thick coloured border:
	//   blue border = bring-up running/not started; green border = RMI4 polling active; red border = bring-up failed.
	//   Box interior turns bright green while a finger is down; finger-0 path leaves a bright red connected trace.
	const TInt KTraceMax = 192;
	TBool TouchBoxDown = EFalse;
	TInt TraceX[KTraceMax], TraceY[KTraceMax], TraceHead = 0, TraceCnt = 0;
	TUint8 TraceBreak[KTraceMax];			// 1 = start of a new stroke (do not connect to previous point)

	extern "C" int A64_P4OverlayOff;		// athena.cpp: non-0 skips all P4 on-screen diagnostics drawing

	void TouchDrawBox(TBool aDown)
		{
		TouchBoxDown = aDown;
		if (A64_P4OverlayOff)
			return;
		volatile TUint32* fb = (volatile TUint32*)A64_Io(A64_FbPhys);
		if (!fb)
			return;
		const TInt bx = A64_FbWidth - 100, by = A64_FbHeight - 160, sz = 76, bd = 4;
		TUint32 border = Polling ? 0xFF20E060u : (BringUpDone ? 0xFFFF4040u : 0xFF4080FFu);
		TUint32 fill = aDown ? 0xFF20E060u : 0xFF203858u;
		for (TInt y = 0; y < sz; ++y)
			{
			volatile TUint32* row = fb + (TUint32)(by + y) * (A64_FbStride / 4) + bx;
			for (TInt x = 0; x < sz; ++x)
				{
				TBool isBorder = (y < bd || y >= sz - bd || x < bd || x >= sz - bd);
				row[x] = isBorder ? border : fill;
				}
			}
		__asm__ __volatile__("dmb sy" ::: "memory");
		}

	// 5x5 bright red pixel block around (x, y) on the mapped framebuffer (clipped to screen bounds).
	void TouchSegDotRaw(volatile TUint32* aFb, TInt aX, TInt aY)
		{
		TInt x0 = aX - 2 < 0 ? 0 : aX - 2, y0 = aY - 2 < 0 ? 0 : aY - 2;
		TInt x1 = aX + 3 > A64_FbWidth ? A64_FbWidth : aX + 3;
		TInt y1 = aY + 3 > A64_FbHeight ? A64_FbHeight : aY + 3;
		for (TInt y = y0; y < y1; ++y)
			{
			volatile TUint32* row = aFb + (TUint32)y * (A64_FbStride / 4);
			for (TInt x = x0; x < x1; ++x)
				row[x] = 0xFFFF2020u;
			}
		}

	// 5px-wide bright red Bresenham line segment (draws one 5x5 dot when endpoints coincide).
	void TouchDrawSegRaw(TInt aX0, TInt aY0, TInt aX1, TInt aY1)
		{
		if (A64_P4OverlayOff)
			return;
		volatile TUint32* fb = (volatile TUint32*)A64_Io(A64_FbPhys);
		if (!fb)
			return;
		TInt dx = aX1 > aX0 ? aX1 - aX0 : aX0 - aX1;
		TInt sx = aX0 < aX1 ? 1 : -1;
		TInt dy = aY1 > aY0 ? aY1 - aY0 : aY0 - aY1;
		dy = -dy;
		TInt sy = aY0 < aY1 ? 1 : -1;
		TInt err = dx + dy;
		TInt guard = 0;
		for (;;)
			{
			TouchSegDotRaw(fb, aX0, aY0);
			if ((aX0 == aX1 && aY0 == aY1) || ++guard > 4000)
				break;
			TInt e2 = 2 * err;
			if (e2 >= dy) { err += dy; aX0 += sx; }
			if (e2 <= dx) { err += dx; aY0 += sy; }
			}
		__asm__ __volatile__("dmb sy" ::: "memory");
		}

	void TouchAddTrace(TInt aX, TInt aY, TBool aNewStroke)
		{
		if (!aNewStroke && TraceCnt > 0)
			{
			TInt last = (TraceHead - 1 + KTraceMax) % KTraceMax;
			TouchDrawSegRaw(TraceX[last], TraceY[last], aX, aY);
			}
		else
			TouchDrawSegRaw(aX, aY, aX, aY);
		TraceX[TraceHead] = aX;
		TraceY[TraceHead] = aY;
		TraceBreak[TraceHead] = aNewStroke ? 1 : 0;
		TraceHead = (TraceHead + 1) % KTraceMax;
		if (TraceCnt < KTraceMax) ++TraceCnt;
		}

	void PostPointer(TRawEvent::TType aType, TInt aX, TInt aY, TInt aFinger)
		{
		TRawEvent e;
		e.Set(aType, aX, aY, 0, (TUint8)aFinger);
		if (Kern::AddEvent(e) == KErrOverflow)
			++TouchDropped;
		}

	void TouchPollDfcFn(TAny*)
		{
		++TouchPollCount;
		TInt nextMs = KPollMs;
		TBool downAny = EFalse, errAny = EFalse;
		TInt attn = AthenaGpioRead(KAttnPin);
		TUint8 st = 0, o[8] = {0, 0, 0, 0, 0, 0, 0, 0};
		TInt r = RmiRead(F01.iData + 1, &st, 1);				// F01 interrupt status read (also releases attention)
		if (r != KErrNone)
			errAny = ETrue;
		// Vendor f12_abs_report: ONE 8-byte burst for finger 0 at data_base + data1_offset (8 <= 20 => unsplit QUP xfer).
		TInt rf = RmiRead(F12.iData + Data1Off, o, 8);
		LastT0 = o[0];
		for (TInt k = 0; k < 5; ++k) F0Bytes[k] = o[k];
		if (rf != KErrNone)
			{
			errAny = ETrue;
			if (Down[0])
				{
				PostPointer(TRawEvent::EButton1Up, LastX[0], LastY[0], 0);
				Down[0] = EFalse;
				}
			}
		else
			{
			// LOS f12_abs_report accepts finger status 1 (finger) and 6 (gloved finger) as touch contact.
			TBool down = (o[0] == 1 || o[0] == 6);
			TInt rx = o[1] | (o[2] << 8), ry = o[3] | (o[4] << 8);
			TInt x = rx, y = ry, mx = MaxX, my = MaxY;
			if (KSwapXY)
				{
				TInt t = x; x = y; y = t;
				t = mx; mx = my; my = t;
				}
			if (KFlipX)
				x = mx - x;
			if (KFlipY)
				y = my - y;
			if (mx <= 0) mx = 1079;
			if (my <= 0) my = 1619;
			x = x * (A64_FbWidth - 1) / mx;
			y = y * (A64_FbHeight - 1) / my;
			x = x < 0 ? 0 : x >= A64_FbWidth ? A64_FbWidth - 1 : x;
			y = y < 0 ? 0 : y >= A64_FbHeight ? A64_FbHeight - 1 : y;
			LastRawX = rx; LastRawY = ry;
			LiveScrX = x; LiveScrY = y;
			if (down)
				{
				downAny = ETrue;
				TouchAddTrace(x, y, !Down[0]);
				}
			if (down && !Down[0])
				PostPointer(TRawEvent::EButton1Down, x, y, 0);
			else if (down && (x != LastX[0] || y != LastY[0]))
				PostPointer(TRawEvent::EPointerMove, x, y, 0);
			else if (!down && Down[0])
				PostPointer(TRawEvent::EButton1Up, LastX[0], LastY[0], 0);
			if (down != Down[0] && ++TouchLogged <= 12)
				Kern::Printf("[touch] finger 0 %s x=%d y=%d (raw %d,%d type %02x attn %d ist %02x)",
					down ? "down" : "up", down ? x : LastX[0], down ? y : LastY[0], rx, ry, o[0], attn, st);
			Down[0] = down;
			if (down)
				{
				LastX[0] = x;
				LastY[0] = y;
				}
			}
		if (errAny)
			{
			TouchErrors++;
			++TouchErrStreak;
			if (TouchErrStreak == 1 || TouchErrStreak == 50)
				Kern::Printf("[touch] poll i2c err streak %d (st %08x op %08x ef %08x)",
					TouchErrStreak, AthenaQupLastDiag(KQupPhys, 0), AthenaQupLastDiag(KQupPhys, 1),
					AthenaQupLastDiag(KQupPhys, 2));
			nextMs = TouchErrStreak >= 50 ? 200 : KPollMs;
			}
		else
			TouchErrStreak = 0;
		TouchDrawBox(downAny);
		{
		static TInt sCnt = 0;
		if ((++sCnt % 4u) == 0)
			{
			TBuf8<128> b5, b6;
			A64Device_Format(b5, "TCH pc=%d dn=%d t0=%02x st=%02x",
				TouchPollCount, downAny ? 1 : 0, F0Bytes[0], st);
			b5.Append((TUint8)0);
			A64_P4Status(5, (const char*)b5.Ptr(), downAny ? 0xFF60FF90u : 0xFF80D8FFu);
			A64Device_Format(b6, "F0 r=%d,%d s=%d,%d o=%02x%02x%02x%02x%02x",
				LastRawX, LastRawY, LiveScrX, LiveScrY, F0Bytes[0], F0Bytes[1], F0Bytes[2], F0Bytes[3], F0Bytes[4]);
			b6.Append((TUint8)0);
			A64_P4Status(6, (const char*)b6.Ptr(), (F0Bytes[0] == 1 || F0Bytes[0] == 6) ? 0xFF60FF90u : 0xFF80D8FFu);
			}
		}
		PollTimer.OneShot(NKern::TimerTicks(nextMs));
		}

	void TouchBringUpDfcFn(TAny*)
		{
		NKern::ThreadEnterCS();
		{
			A64_P4Status(5, "TCH bring-up running (box blue)", 0xFF80D8FFu);
			// Attention pin only; NEVER configure or drive gpio 53 (shared LCD panel reset).
			AthenaGpioSetCtl(KAttnPin, 3u);						// function gpio (0), pull-up (3), OE=0
			TouchDrawBox(EFalse);
			A64_P4Status(3, "TCH step1 gpio67 ok, sleep50ms", 0xFF80D8FFu);
			NKern::Sleep(NKern::TimerTicks(50));
			A64_P4Status(3, "TCH step2 QUP4 bus init...", 0xFF80D8FFu);
			TInt r = AthenaQupBusInit(KQupPhys, KRcgOff, KCbcrOff, KSdaPin, KSclPin, KI2cFunc);
			Kern::Printf("[touch] QUP4 init r=%d; gpio14 ctl=%08x gpio15 ctl=%08x gpio67(attn) ctl=%08x lvl=%d",
				r, AthenaGpioGetCtl(14), AthenaGpioGetCtl(15), AthenaGpioGetCtl(KAttnPin), AthenaGpioRead(KAttnPin));
			{
			TBuf8<128> b;
			A64Device_Format(b, "TCH QUP4 r=%d st=%08x io=%06x cbcr=%08x",
				r, AthenaQupReadReg(KQupPhys, 0x004), AthenaQupReadReg(KQupPhys, 0x008),
				AthenaQupReadReg(0x00100000, 0x1f008));
			b.Append((TUint8)0);
			A64_P4Status(3, (const char*)b.Ptr(), r == EQupOk ? 0xFF80D8FFu : 0xFFFF7060u);
			}
			if (r == EQupOk)
				{
				TInt rAddr = EQupStateErr, att = 0; TUint8 pgReg = 0xff, pgVal = 0xff;
				for (att = 0; att < 5; ++att)
					{
					pgVal = 0xff;
					rAddr = AthenaQupWriteRead(KQupPhys, KRmiAddr, &pgReg, 1, &pgVal, 1);
					if (rAddr == EQupOk) break;
					NKern::Sleep(NKern::TimerTicks(200));
					}
				RmiPage = -1;
				Kern::Printf("[touch] 0x70 page-reg read r=%d val=%02x after %d try", rAddr, pgVal, att);

				TInt pdtErr = rAddr != EQupOk ? rAddr : EQupOk, passOk = EFalse;
				for (TInt attempt = 0; attempt < 4 && !passOk; ++attempt)
					{
					if (attempt) NKern::Sleep(NKern::TimerTicks(150));
					F01.iFound = F12.iFound = EFalse;
					F01.iQuery = F01.iCtrl = F01.iData = 0;
					F12.iQuery = F12.iCtrl = F12.iData = 0;
					RmiPage = -1;
					passOk = ETrue;
					PdtMatch = 0;
					F12Slot = 0;
					{
					TBuf8<128> sb;
					A64Device_Format(sb, "TCH PDT scan att=%d/4...", attempt + 1);
					sb.Append((TUint8)0);
					A64_P4Status(4, (const char*)sb.Ptr(), 0xFF80D8FFu);
					}
					// KEY2 Linux synaptics_dsx_2.7/synaptics_dsx_core.h: PDT_START=0xe9, PDT_END=0xd0 (strictly >).
					// Only 0xe9,0xe3,0xdd,0xd7,0xd1 are PDT entries; below 0xd0 are function registers!
					for (TInt page = 0; page < 2; ++page)
						for (TInt addr = 0xe9; addr > 0xd0; addr -= 6)
							{
							TUint8 e[6];
							TInt pr = RmiRead(((TUint)page << 8) | addr, e, 6);
							if (pr != KErrNone)
								{
								pdtErr = pr;
								Kern::Printf("[touch] pdt att %d page %d @%02x read err %d (st %08x op %08x ef %08x)",
									attempt, page, addr, pr, AthenaQupLastDiag(KQupPhys, 0),
									AthenaQupLastDiag(KQupPhys, 1), AthenaQupLastDiag(KQupPhys, 2));
								passOk = EFalse;
								page = 2;
								break;
								}
							Kern::Printf("[touch] pdt page %d @%02x: q=%02x cmd=%02x ctrl=%02x d=%02x ints=%d fn=%02x",
								page, addr, e[0], e[1], e[2], e[3], e[4] & 7, e[5]);
							if (e[5] == 0 || e[5] == 0xff)
								break;
							SFn* fn = page != 0 || !(e[4] & 7) ? NULL :
								e[5] == 0x01 ? &F01 : e[5] == 0x12 ? &F12 : NULL;
							if (fn)
								{
								// Re-read the 6 PDT entry bytes individually to cross-check burst read.
								TUint8 es[6] = {0};
								for (TInt ek = 0; ek < 6; ++ek)
									if (RmiRead(((TUint)page << 8) | (addr + ek), &es[ek], 1) != KErrNone)
										es[ek] = e[ek];
								fn->iQuery = es[0];
								fn->iCtrl = es[2];
								fn->iData = es[3];
								fn->iFound = ETrue;
								TInt bm = 1;
								for (TInt ek = 0; ek < 6; ++ek) if (es[ek] != e[ek]) bm = 0;
								PdtMatch += bm;
								if (e[5] == 0x12) F12Slot = addr;
								}
							}
					if (!F01.iFound || !F12.iFound)
						passOk = EFalse;
					}

				if (!F01.iFound || !F12.iFound || !passOk)
					{
					TUint8 fReg = 0, fVal = 0;
					TInt r38 = AthenaQupWriteRead(KQupPhys, 0x38, &fReg, 1, &fVal, 1);
					Kern::Printf("[touch] PDT failed: F01=%d F12=%d pdtErr=%d rAddr=%d(%02x) r38=%d(%02x) st=%08x",
						F01.iFound ? 1 : 0, F12.iFound ? 1 : 0, pdtErr, rAddr, pgVal, r38, fVal,
						AthenaQupLastDiag(KQupPhys, 0));
					TBuf8<128> b;
					A64Device_Format(b, "TCH fail e=%d r70=%d:%02x r38=%d:%02x st=%08x",
						pdtErr, rAddr, pgVal, r38, fVal, AthenaQupLastDiag(KQupPhys, 0));
					b.Append((TUint8)0);
					A64_P4Status(4, (const char*)b.Ptr(), 0xFFFF7060u);
					}
				else
					{
					TInt rs = RmiSetup();
					{
					TBuf8<128> pb;
					A64Device_Format(pb, "F12@%02x q=%02x ct=%02x d=%02x F01 q=%02x d=%02x m=%d",
						F12Slot, F12.iQuery, F12.iCtrl, F12.iData, F01.iQuery, F01.iData, PdtMatch);
					pb.Append((TUint8)0);
					A64_P4Status(3, (const char*)pb.Ptr(), PdtMatch == 2 ? 0xFF60FF90u : 0xFFFFD020u);
					}
					// Slots 4/7/8/11 are filled by RmiSetup() (F01 self-test, ctrl offsets, max range, raw query bytes).
					PollDfc.SetDfcQ(TouchQ);
					Polling = ETrue;
					TouchDrawBox(EFalse);
					PollTimer.OneShot(NKern::TimerTicks(KPollMs));
					Kern::Printf("[touch] polling started (15 ms), setup r=%d", rs);
					}
				}
			}
		BringUpDone = ETrue;
		NKern::ThreadLeaveCS();
		}
	}

// Strong override of weak hook in athena_qup.cpp, called every 300 ms by the P4 status redraw timer.
// Keeps the touch status box and recent finger trace visible on top of EWSRV window repaints.
extern "C" void A64_P4TouchOverlay(void)
	{
	TouchDrawBox(TouchBoxDown);
	TInt prev = -1;
	for (TInt i = 0; i < TraceCnt; ++i)
		{
		TInt idx = (TraceHead - TraceCnt + i + KTraceMax) % KTraceMax;
		if (i > 0 && !TraceBreak[idx] && prev >= 0)
			TouchDrawSegRaw(TraceX[prev], TraceY[prev], TraceX[idx], TraceY[idx]);
		else
			TouchDrawSegRaw(TraceX[idx], TraceY[idx], TraceX[idx], TraceY[idx]);
		prev = idx;
		}
	}

void A64StartTouch()
	{
	_LIT(KName, "TouchQ");
	TInt r = Kern::DynamicDfcQCreate(TouchQ, 24, KName);
	if (r != KErrNone)
		{
		Kern::Printf("[touch] no DFC queue: %d", r);
		return;
		}
	BringUpDfc.SetDfcQ(TouchQ);
	BringUpDfc.Enque();
	}

static TA64DevState TouchStatus(TDes8& aDetail)
	{
	if (Polling)
		{
		A64Device_Format(aDetail, "RMI4 @0x70 %dx%d, %d fingers, polled %d ms; err %d, drop %d",
			MaxX, MaxY, Fingers, KPollMs, TouchErrors, TouchDropped);
		return TouchErrors ? EA64DevPartial : EA64DevOk;
		}
	A64Device_Format(aDetail, "stopped: bring-up done %d (gpio 53 reset left untouched)", BringUpDone ? 1 : 0);
	return BringUpDone ? EA64DevError : EA64DevStarting;
	}
A64_DEVICE("touch", "Screen touch (Synaptics RMI4)", "athena_touch", TouchStatus);
