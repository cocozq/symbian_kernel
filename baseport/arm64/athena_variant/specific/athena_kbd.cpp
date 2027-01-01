// SPDX-License-Identifier: Apache-2.0
//
// athena_kbd.cpp -- BlackBerry KEY2 (athena) physical QWERTY keyboard: STMPE keypad controller (stmpe-keypad-bbry.c)
// at I2C 0x40 on BLSP1 QUP1 (0x0c175000, SDA gpio2 / SCL gpio3, mux func 3, 400 kHz QUP Tag2 FIFO).
// Pins from the target's DTB node stmpe_keypad@40:
//   st,vdd-gpio        = gpio 42 (1.8 V / enable GPIO, shared with keyboard touchpad power_1p8_en: driven HIGH)
//   st,keypad-reset    = gpio 61 (flags 3 = active-low open-drain: driven low 5 ms then high, 120 ms boot settle)
//   st,keypad-kp-int   = gpio 13 (input with pull-up; read for diagnostics, polling is on a 15 ms timer instead of IRQ)
// Matrix: the 35-entry linux,keymap of the DTB gives row_mask 0xf8, col_mask 0x00f7 (registers 0x30 / 0x31 LE u16).
// FIFO: read 5 bytes from KPC_DATA (0x3a) via repeated START; a byte is a key event iff (b & 0x78) != 0x78, with
//   down = !(b & 0x80), row = b & 7, col = (b >> 3) & 0xf (stmpe_handle_keypress). Events post EKeyDown/EKeyUp via
//   Kern::AddEvent so the window server + EKDATA handle Shift/repeat/console translation (no Sleep in the hot path).
// KEY2 has no dedicated number row: physical Alt (matrix idx 0x1e = row3 col6, prow3 c1) and Sym (idx 0x1a = row3 col2,
// prow4 c8) act as a driver-held Fn layer (Alt/Sym+Q..P -> digits 1..0, plus common punctuation); holding Fn and
// pressing M toggles the on-screen kernel log overlay back on for debugging. The overlay auto-hides 12 s after
// polling starts so the eshell window on the window server is clean. No GIC interrupts are bound.
#include <kernel/kern_priv.h>
#include <e32keys.h>
#include "board.h"
#include "athena_qup.h"
#include "a64_device.h"

extern "C" int AthenaSpmi_ReadByte(unsigned aSid, unsigned aAddr);
extern "C" void A64_P4Status(int aSlot, const char* aText, unsigned aColor);

namespace
	{
	const unsigned int KQupPhys = 0x0c175000, KRcgOff = 0x19020, KCbcrOff = 0x19008;
	const unsigned int KSdaPin = 2, KSclPin = 3, KI2cFunc = 3;
	const unsigned int KAddr = 0x40;						// STMPE1801 i2c address

	// STMPE registers (stmpe-keypad-bbry.c)
	const unsigned int RChipId = 0x00, RIntCtrl = 0x04, RIntEnMask = 0x06, RIntSta = 0x08;
	const unsigned int RKpcRow = 0x30, RKpcCol = 0x31, RKpcCtrlLow = 0x33, RKpcCtrlMid = 0x34;
	const unsigned int RKpcCtrlHigh = 0x35, RKpcCmd = 0x36, RKpcData = 0x3a;
	const unsigned char KChipId = 0xc1;
	const unsigned int KIntKeypad = 0x02, KIntOverflow = 0x04, KNoKeyMask = 0x78;

	const unsigned int KIdxFnSym = (3 << 3) | 2;			// matrix r3 c2 (prow4 c8: physical Sym)
	const unsigned int KIdxFnAlt = (3 << 3) | 6;			// matrix r3 c6 (prow3 c1: physical Alt)
	const unsigned int KIdxSpace = (3 << 3) | 0;			// matrix 0x18 (Space; Fn+Space toggles status overlay)
	const unsigned int KPollMs = 15, KOverlayHideMs = 12000;

	// EPOC scan codes per matrix index (row*8 + col) for the populated keys of linux,keymap; 0 = unused or a
	// driver-tracked modifier (0x1a Sym/RightAlt, 0x1e Alt/LeftAlt). Non-letter DTB keycodes mapped per CocoIME
	// HkbConfig.kt initKeysMapDefault (0 = KEYCODE_0 at 0x1d, 4 = KEYCODE_4 at 0x3e); Fn symbols follow altKeyMapEn.
	const TInt KScan[64] =
		{
		0, 0, 0, 0, 0, 0, 0, 0,							// row 0
		0, 0, 0, 0, 0, 0, 0, 0,							// row 1
		0, 0, 0, 0, 0, 0, 0, 0,							// row 2
		EStdKeySpace, 'Q', 0, 0, 'A', '0', 0, 'W',		// row 3 (0x1d = KEYCODE_0 -> '0')
		'Z', 'E', 'P', 0, 'D', EStdKeyLeftShift, 'X', 'S',	// row 4
		'C', 'R', EStdKeyFullStop, 0, 'T', 'F', 'V', 'G',	// row 5
		'N', 'U', EStdKeyEnter, 0, 'Y', 'J', 'B', 'H',		// row 6
		'M', 'O', EStdKeyBackspace, 0, 'I', 'K', '4', 'L'	// row 7 (0x3e = KEYCODE_4 -> '4')
		};

	TDynamicDfcQue* KbdQ = NULL;
	volatile TBool KbPolling = EFalse, KbBringUpDone = EFalse;
	TInt KbChipId = -1, KbBusInit = KErrNotReady;
	volatile TInt KbErrors = 0, KbDropped = 0, KbKeysDown = 0, KbEventsPosted = 0;
	TInt KbErrStreak = 0;
	TInt KbLastIntSta = -1, KbPollCount = 0, KbLastIntStaSeen = -2;
	TUint8 KbCfgRow = 0xff, KbCfgCol = 0xff, KbCfgCmd = 0xff;
	TInt HeldTicks[64];
	volatile TInt KbWatchdogRel = 0;
	TUint8 KbLastDnRaw = 0xff, KbLastUpRaw = 0xff;
	TUint8 KbLastEvtBatch[5] = {0xff, 0xff, 0xff, 0xff, 0xff};

	// Matrix index state: modifier hold flags and the scan code actually posted on EKeyDown (0 = not down) so the
	// matching EKeyUp always releases the exact scan code that went down, even if Fn was released first.
	TBool FnSymDown = EFalse, FnAltDown = EFalse;
	TBool FnHeld() { return FnSymDown || FnAltDown; }
	TInt PostedScan[64];
	TBool MacroTap[64];
	}

// Forward declarations of DFC callbacks (C++03: declare before use in timer callbacks).
static void KbPollDfcFn(TAny*);
static void KbHideDfcFn(TAny*);
static TDfc KbPollDfc(KbPollDfcFn, NULL, 1);
static TDfc KbHideDfc(KbHideDfcFn, NULL, 1);
static void KbPollTimerFn(TAny*) { KbPollDfc.Add(); }
static void KbHideTimerFn(TAny*) { KbHideDfc.Add(); }
static NTimer KbPollTimer(KbPollTimerFn, NULL);
static NTimer KbHideTimer(KbHideTimerFn, NULL);

namespace
	{
	void PostKey(TRawEvent::TType aType, TInt aScan)
		{
		TRawEvent e;
		e.Set(aType, aScan);
		if (Kern::AddEvent(e) == KErrOverflow)
			++KbDropped;
		else
			++KbEventsPosted;
		}

	// Exact KEY2 Alt/Sym layer from CocoIME HkbConfig.kt initAltKeyMapDefault() (altKeyMapEn), verified against
	// keymap.cpp convKeyCodes_base / convKeyCodes_shift:
	//   Q=#, W..R=1..3, T=(, Y=), U=_, I=-, O=+, P=@; A=*, S..F=4..6, G=/, H=:, J=;, K=', L=";
	//   Z..C=7..9, V=?, B=!, N=,, M=.; KEYCODE_0 (0x1d) = 0, KEYCODE_4 (0x3e) = $.
	// Characters present in convKeyCodes_base are posted as their plain scan code (no Shift needed); characters
	// only produced with Shift return aShift=ETrue and their base scan code so HandleSlot emits a Shift-tap macro.
	TInt FnTranslate(TInt aIdx, TInt aScan, TBool& aShift)
		{
		aShift = EFalse;
		if (aIdx == 0x3e)					// KEYCODE_4 -> '$' (Shift+'4')
			{ aShift = ETrue; return '4'; }
		switch (aScan)
			{
		case 'Q': return EStdKeyHash;				// '#' = 0x7f
		case 'W': return '1';
		case 'E': return '2';
		case 'R': return '3';
		case 'T': aShift = ETrue; return '9';		// '('
		case 'Y': aShift = ETrue; return '0';		// ')'
		case 'U': aShift = ETrue; return EStdKeyMinus;	// '_'
		case 'I': return EStdKeyMinus;				// '-'
		case 'O': aShift = ETrue; return EStdKeyEquals;	// '+' (Shift+'=')
		case 'P': aShift = ETrue; return EStdKeySingleQuote;	// '@'
		case 'A': aShift = ETrue; return '8';		// '*'
		case 'S': return '4';
		case 'D': return '5';
		case 'F': return '6';
		case 'G': return EStdKeyForwardSlash;		// '/'
		case 'H': aShift = ETrue; return EStdKeySemiColon;	// ':'
		case 'J': return EStdKeySemiColon;			// ';'
		case 'K': return EStdKeySingleQuote;		// '\''
		case 'L': aShift = ETrue; return '3';		// '"'
		case 'Z': return '7';
		case 'X': return '8';
		case 'C': return '9';
		case 'V': aShift = ETrue; return EStdKeyForwardSlash;	// '?'
		case 'B': aShift = ETrue; return '1';		// '!'
		case 'N': return EStdKeyComma;				// ','
		case 'M': return EStdKeyFullStop;			// '.'
		default:  return aScan;
			}
		}

	TInt WrReg(unsigned int aReg, unsigned int aVal)
		{
		TUint8 b[2] = {(TUint8)aReg, (TUint8)aVal};
		return AthenaQupWrite(KQupPhys, KAddr, b, 2);
		}

	void ReleaseAll()
		{
		for (TInt i = 0; i < 64; ++i)
			{
			if (PostedScan[i])
				{
				if (!MacroTap[i])
					PostKey(TRawEvent::EKeyUp, PostedScan[i]);
				MacroTap[i] = EFalse;
				PostedScan[i] = 0;
				}
			}
		FnSymDown = FnAltDown = EFalse;
		}

	void HandleSlot(TUint8 b)
		{
		TBool down = (b & 0x80) == 0;
		unsigned int row = b & 7, col = (b >> 3) & 0xf;
		if (col >= 8)
			return;
		TInt idx = (TInt)((row << 3) | col);

		// Driver-held Fn modifiers (physical Sym / Alt): never posted raw as EStdKeyAlt.
		if (idx == (TInt)KIdxFnSym || idx == (TInt)KIdxFnAlt)
			{
			TBool* slot = (idx == (TInt)KIdxFnSym) ? &FnSymDown : &FnAltDown;
			*slot = down;
			return;
			}

		TInt scan = KScan[idx];
		if (down)
			{
			if (!scan || PostedScan[idx])
				return;										// duplicate down for a key we still hold: ignore
			if (FnHeld() && idx == (TInt)KIdxSpace)
				{
				A64_ConsoleShow(!A64_ConsoleShown());
				return;
				}
			TBool sh = EFalse;
			TInt out = FnHeld() ? FnTranslate(idx, scan, sh) : scan;
			if (sh)
				{
				// CKeyTranslatorX tracks Shift internally (KPersistentModifiers). Tap LeftShift around the key
				// atomically so KeyTranslator emits keyCode = target char and ends with Shift fully released;
				// the matching EKeyUp already happened here, so physical release must not post another EKeyUp.
				PostKey(TRawEvent::EKeyDown, EStdKeyLeftShift);
				PostKey(TRawEvent::EKeyDown, out);
				PostKey(TRawEvent::EKeyUp, out);
				PostKey(TRawEvent::EKeyUp, EStdKeyLeftShift);
				MacroTap[idx] = ETrue;
				}
			else
				{
				PostKey(TRawEvent::EKeyDown, out);
				MacroTap[idx] = EFalse;
				}
			PostedScan[idx] = out;
			HeldTicks[idx] = 0;
			KbLastDnRaw = b;
			++KbKeysDown;
			}
		else
			{
			if (PostedScan[idx])
				{
				if (!MacroTap[idx])
					PostKey(TRawEvent::EKeyUp, PostedScan[idx]);
				MacroTap[idx] = EFalse;
				PostedScan[idx] = 0;
				KbLastUpRaw = b;
				}
			HeldTicks[idx] = 0;
			}
		}

	TInt HeldNow()
		{
		TInt n = 0;
		for (TInt i = 0; i < 64; ++i)
			if (PostedScan[i]) ++n;
		return n;
		}

	void PollSideKeys()
		{
		// KEY2 side keys (matching bonito a64_keys.cpp, strictly read-only SPMI observer):
		//   Power:   PM660 PON RT_STS (sid=0, 0x0810) bit 0, active-HIGH -> EStdKeyDevice0
		//   VolDown: PM660 PON RT_STS (sid=0, 0x0810) bit 1, active-HIGH -> EStdKeyDecVolume
		//   VolUp:   PM660L GPIO7 RT_STS (sid=2, 0xc610) bit 0, active-LOW -> EStdKeyIncVolume
		static TBool sPower = EFalse, sVolDown = EFalse, sVolUp = EFalse;
		int pon = AthenaSpmi_ReadByte(0, 0x0810);
		int g7 = AthenaSpmi_ReadByte(2, 0xc610);
		if (pon >= 0)
			{
			TBool pwr = (pon & 1) != 0;
			if (pwr != sPower)
				{
				sPower = pwr;
				PostKey(pwr ? TRawEvent::EKeyDown : TRawEvent::EKeyUp, EStdKeyDevice0);
				Kern::Printf("[keys] Power %s (pon=0x%02x)", pwr ? "DOWN" : "UP", (unsigned)pon);
				}
			TBool dn = (pon & (1 << 1)) != 0;
			if (dn != sVolDown)
				{
				sVolDown = dn;
				PostKey(dn ? TRawEvent::EKeyDown : TRawEvent::EKeyUp, EStdKeyDecVolume);
				Kern::Printf("[keys] VolDown %s (pon=0x%02x)", dn ? "DOWN" : "UP", (unsigned)pon);
				}
			}
		if (g7 >= 0)
			{
			TBool up = (g7 & 1) == 0;
			if (up != sVolUp)
				{
				sVolUp = up;
				PostKey(up ? TRawEvent::EKeyDown : TRawEvent::EKeyUp, EStdKeyIncVolume);
				Kern::Printf("[keys] VolUp %s (g7=0x%02x)", up ? "DOWN" : "UP", (unsigned)g7);
				}
			}
		}

	void KbShowLive(TInt aIntSta)
		{
		PollSideKeys();
		KbLastIntSta = aIntSta;
		if (aIntSta != KbLastIntStaSeen || (++KbPollCount % 48u) == 1u)
			{
			KbLastIntStaSeen = aIntSta;
			KbPollCount = (KbPollCount % 48u) + 1u;
			TBuf8<128> b;
			A64Device_Format(b, "KBD live ist=%02x dn=%d ev=%d er=%d cfg=%02x/%02x/%02x",
				aIntSta, HeldNow(), KbEventsPosted, KbErrors, KbCfgRow, KbCfgCol, KbCfgCmd);
			b.Append((TUint8)0);
			A64_P4Status(2, (const char*)b.Ptr(), HeldNow() ? 0xFFFFD020u : 0xFF60FF90u);
			}
		TBuf8<128> r;
		A64Device_Format(r, "KBD raw %02x %02x %02x %02x %02x",
			KbLastEvtBatch[0], KbLastEvtBatch[1], KbLastEvtBatch[2], KbLastEvtBatch[3], KbLastEvtBatch[4]);
		r.Append((TUint8)0);
		A64_P4Status(9, (const char*)r.Ptr(), 0xFF80D8FFu);
		A64Device_Format(r, "KBD dn=%02x up=%02x wd=%d drop=%d",
			KbLastDnRaw, KbLastUpRaw, KbWatchdogRel, KbDropped);
		r.Append((TUint8)0);
		A64_P4Status(10, (const char*)r.Ptr(), 0xFF80D8FFu);
		}
	}

	void KbPollDfcFn(TAny*)
		{
		TInt nextMs = KPollMs;
		TUint8 reg = RIntSta, st = 0;
		TInt r = AthenaQupWriteRead(KQupPhys, KAddr, &reg, 1, &st, 1);
		if (r != EQupOk)
			{
			st = 0xff;
			KbErrors++;
			KbErrStreak++;
			if (KbErrStreak == 1 || KbErrStreak == 50)
				Kern::Printf("[kbd] INT_STA read err %d (st %08x op %08x ef %08x)",
					r, AthenaQupLastDiag(KQupPhys, 0), AthenaQupLastDiag(KQupPhys, 1), AthenaQupLastDiag(KQupPhys, 2));
			if (KbErrStreak >= 50)
				nextMs = 200;
			}
		else
			{
			KbErrStreak = 0;
			if (st & KIntOverflow)
				{
				ReleaseAll();
				Kern::Printf("[kbd] FIFO overflow: released held keys");
				}
			// Anti-stuck-key safety net: WS KeyRepeat starts on EKeyDown and stops ONLY on EKeyUp (ws_main.cpp).
			// Never let a single logical key stay held by our driver for more than ~10 s regardless of FIFO state.
			for (TInt i = 0; i < 64; ++i)
				if (PostedScan[i])
					{
					if (MacroTap[i])
						{
						MacroTap[i] = EFalse;				// macro tap already delivered EKeyUp
						PostedScan[i] = 0;
						HeldTicks[i] = 0;
						}
					else if (++HeldTicks[i] > 660)
						{
						PostKey(TRawEvent::EKeyUp, PostedScan[i]);
						PostedScan[i] = 0;
						HeldTicks[i] = 0;
						++KbWatchdogRel;
						}
					}
				else
					HeldTicks[i] = 0;
			if (st & (KIntKeypad | KIntOverflow))
				{
				// Vendor stmpe_handle_keypress: read 5-byte KPC_DATA block, but ONLY inspect the first 3 slots
				// (KEYPAD_MAX_KEY_BUFFER = 3; slots 3-4 of the 5-byte block are not key FIFO entries).
				// do { ... } while (num_events > 0), bounded to 8 batches per poll so a bad FIFO cannot flood AddEvent.
				for (TInt batch = 0; batch < 8; ++batch)
					{
					TUint8 data[5] = {0xff, 0xff, 0xff, 0xff, 0xff};
					unsigned char dataReg = RKpcData;
					r = AthenaQupWriteRead(KQupPhys, KAddr, &dataReg, 1, data, 5);
					if (r != EQupOk)
						{
						KbErrors++;
						if (KbErrors < 10)
							Kern::Printf("[kbd] KPC_DATA read err %d", r);
						break;
						}
					TInt numEvents = 0;
					TBool anyKeyByte = EFalse;
					for (TInt i = 0; i < 3; ++i)
						{
						TUint8 b = data[i];
						if ((b & KNoKeyMask) == KNoKeyMask)
							continue;
						anyKeyByte = ETrue;
						TBool down = (b & 0x80) == 0;
						unsigned int col = (b >> 3) & 0xf;
						if (col >= 8)
							continue;
						TInt idx = (TInt)(((b & 7) << 3) | col);
						TBool held = (idx == (TInt)KIdxFnSym) ? FnSymDown :
							(idx == (TInt)KIdxFnAlt) ? FnAltDown : (PostedScan[idx] != 0);
						if (!down || !held)
							++numEvents;						// vendor: counts UPs and non-repeat DOWNs
						HandleSlot(b);
						}
					if (anyKeyByte)
						{
						for (TInt i = 0; i < 5; ++i)
							KbLastEvtBatch[i] = data[i];
						}
					if (!numEvents)
						break;
					}
				}
			}
		KbShowLive(st);
		KbPollTimer.OneShot(NKern::TimerTicks(nextMs));
		}

	void KbHideDfcFn(TAny*)
		{
		A64_ConsoleShow(0);
		Kern::Printf("[kbd] kernel console hidden for eshell (Alt/Sym+M to toggle it back)");
		}

	void KbBringUpDfcFn(TAny*)
		{
		NKern::ThreadEnterCS();
		// Power/reset per vendor stmpe-keypad-bbry.c probe (NOT the #if 0 branch):
		//   probe body unconditionally drives st,vdd-gpio (GPIO 42) output HIGH when gpio_is_valid (it is valid = 42),
		//   enables st,vdd regulator, then stmpe_power_enable sets reset GPIO 61 high, sleeps 20 ms + 100 ms in probe.
		// DTB st,keypad-reset flags = 3 (active-low + open-drain): pulse GPIO 61 low 5 ms then release high.
		A64_P4Status(0, "KBD step0 pre-gpio42/61", 0xFF80D8FFu);
		const TInt g42Pre = AthenaGpioRead(42), g61Pre = AthenaGpioRead(61);
		AthenaGpioWriteOut(42, 1);							// st,vdd-gpio: NEVER leave low (unpowered STMPE -> NACK)
		A64_P4Status(0, "KBD step1 g42 set high", 0xFF80D8FFu);
		AthenaGpioWriteOut(61, 0);
		NKern::Sleep(NKern::TimerTicks(5));
		AthenaGpioWriteOut(61, 1);
		AthenaGpioSetCtl(13, 3u);								// INT GPIO 13: function gpio (0), pull-up (3), OE=0
		A64_P4Status(0, "KBD step2 rst done sleeping120ms", 0xFF80D8FFu);
		NKern::Sleep(NKern::TimerTicks(120));

		A64_P4Status(0, "KBD step3 bus init QUP1...", 0xFF80D8FFu);
		KbBusInit = AthenaQupBusInit(KQupPhys, KRcgOff, KCbcrOff, KSdaPin, KSclPin, KI2cFunc);
		Kern::Printf("[kbd] QUP1 init r=%d; g2=%08x g3=%08x g42:%d>%d g61:%d>%d int13=%d",
			KbBusInit, AthenaGpioGetCtl(2), AthenaGpioGetCtl(3), g42Pre, AthenaGpioRead(42),
			g61Pre, AthenaGpioRead(61), AthenaGpioRead(13));
		{
		TBuf8<128> b;
		A64Device_Format(b, "QUP1 r=%d st=%08x io=%06x g42:%d>%d g61:%d>%d cbcr=%08x",
			KbBusInit, AthenaQupReadReg(KQupPhys, 0x004), AthenaQupReadReg(KQupPhys, 0x008),
			g42Pre, AthenaGpioRead(42), g61Pre, AthenaGpioRead(61),
			AthenaQupReadReg(0x00100000, 0x19008));
		b.Append((TUint8)0);
		A64_P4Status(0, (const char*)b.Ptr(), KbBusInit == EQupOk ? 0xFF60FF90u : 0xFFFF7060u);
		}
		if (KbBusInit != EQupOk)
			{
			KbBringUpDone = ETrue;
			NKern::ThreadLeaveCS();
			return;
			}

		// Chip ID probe: expect 0xc1 (STMPE1801). Vendor retries 5x at 500 ms after power-on settle.
		A64_P4Status(1, "KBD step4 chip-id probe @400k...", 0xFF80D8FFu);
		unsigned char reg = RChipId, id = 0;
		TInt r = EQupStateErr, tries = 0;
		for (tries = 0; tries < 4; ++tries)
			{
			id = 0;
			r = AthenaQupWriteRead(KQupPhys, KAddr, &reg, 1, &id, 1);
			if (r == EQupOk && id == KChipId)
				break;
			NKern::Sleep(NKern::TimerTicks(120));
			}
		TUint8 stW400 = (TUint8)AthenaQupLastDiag(KQupPhys, 0), stW400Hi = (TUint8)(AthenaQupLastDiag(KQupPhys, 0) >> 16);
		if (r != EQupOk || id != KChipId)
			{
			// Isolate pure 1-byte register-pointer write (no read) vs write+repeated-start read, then 100 kHz fallback.
			TInt w400 = AthenaQupWrite(KQupPhys, KAddr, &reg, 1);
			AthenaQupSetClkCtl(KQupPhys, (3u << 24) | (3u << 26) | (62u << 16) | 124u);	// 100 kHz: fs_div 124, ht_div 62
			TInt r100 = EQupStateErr, tries100 = 0; unsigned char id100 = 0;
			for (tries100 = 0; tries100 < 4; ++tries100)
				{
				id100 = 0;
				r100 = AthenaQupWriteRead(KQupPhys, KAddr, &reg, 1, &id100, 1);
				if (r100 == EQupOk && id100 == KChipId) break;
				NKern::Sleep(NKern::TimerTicks(150));
				}
			TInt w100 = AthenaQupWrite(KQupPhys, KAddr, &reg, 1);
			// Read-only neighbour probes on the same QUP1 bus to tell bus-wide failure from STMPE-only power:
			// touchpad 0x20: read page-select register 0xff (1 byte); LED driver 0x30: read register 0x00 (1 byte).
			unsigned char pgReg = 0xff, pgVal = 0, lReg = 0, lVal = 0;
			TInt r20 = AthenaQupWriteRead(KQupPhys, 0x20, &pgReg, 1, &pgVal, 1);
			TInt r30 = AthenaQupWriteRead(KQupPhys, 0x30, &lReg, 1, &lVal, 1);
			Kern::Printf("[kbd] probe w400=%d r100=%d id100=%02x w100=%d r20=%d(%02x) r30=%d(%02x) st=%08x",
				w400, r100, id100, w100, r20, pgVal, r30, lVal, AthenaQupLastDiag(KQupPhys, 0));
			{
			TBuf8<128> b;
			A64Device_Format(b, "PR w4=%d w1=%d r1=%d i1=%02x p20=%d:%02x l30=%d:%02x",
				w400, w100, r100, id100, r20, pgVal, r30, lVal);
			b.Append((TUint8)0);
			A64_P4Status(2, (const char*)b.Ptr(), 0xFFFFD020u);
			}
			if (r100 == EQupOk && id100 == KChipId)
				{
				// 100 kHz works: keep the 100 kHz divider for polling.
				r = r100; id = id100;
				}
			else
				{
				// Restore 400 kHz for last diag line reporting consistency (not required since not polling).
				AthenaQupSetClkCtl(KQupPhys, (3u << 24) | (3u << 26) | (14u << 16) | 28u);
				}
			(void)stW400; (void)stW400Hi;
			}
		KbChipId = (r == EQupOk) ? (TInt)id : -1;
		Kern::Printf("[kbd] chip-id id=%02x r=%d (want c1; i2c diag st=%08x op=%08x ef=%08x)",
			id, r, AthenaQupLastDiag(KQupPhys, 0), AthenaQupLastDiag(KQupPhys, 1), AthenaQupLastDiag(KQupPhys, 2));
		{
		TBuf8<128> b;
		A64Device_Format(b, "KBD id=%02x r=%d st=%08x op=%08x ef=%08x",
			id, r, AthenaQupLastDiag(KQupPhys, 0), AthenaQupLastDiag(KQupPhys, 1), AthenaQupLastDiag(KQupPhys, 2));
		b.Append((TUint8)0);
		A64_P4Status(1, (const char*)b.Ptr(), (r == EQupOk && id == KChipId) ? 0xFF60FF90u : 0xFFFF7060u);
		}
		if (r != EQupOk || id != KChipId)
			{
			KbBringUpDone = ETrue;
			NKern::ThreadLeaveCS();
			return;
			}

		// Configure keypad scan engine in vendor stmpe_keypad_configure order:
		// KPC_CMD=0 -> KPC_ROW -> KPC_COL(2-byte LE) -> CTRL_LOW -> CTRL_MID -> CTRL_HIGH -> INT_EN_MASK -> INT_CTRL -> KPC_CMD=1.
		const TUint8 cfg1[][2] = {{RKpcCmd, 0x00}, {RKpcRow, 0xf8}};
		TInt errs = 0, lastErr = 0;
		for (TInt i = 0; i < (TInt)(sizeof(cfg1) / sizeof(cfg1[0])); ++i)
			{ TInt w = WrReg(cfg1[i][0], cfg1[i][1]); if (w != EQupOk) { ++errs; lastErr = w; } }
		TUint8 colBuf[3] = {RKpcCol, 0xf7, 0x00};
		TInt wc = AthenaQupWrite(KQupPhys, KAddr, colBuf, 3);
		if (wc != EQupOk) { ++errs; lastErr = wc; }
		const TUint8 cfg2[][2] = {
			{RKpcCtrlLow, (2 << 4)},						// scan_count 2
			{RKpcCtrlMid, (10 << 1)},						// debounce 10
			{RKpcCtrlHigh, 0x00},							// 60 Hz scan frequency
			{RIntEnMask, (KIntKeypad | KIntOverflow)},		// 0x06: keypad + overflow
			{RIntCtrl, 0x01},								// global interrupt control enable
			{RKpcCmd, 0x01}									// scan enable
			};
		for (TInt i = 0; i < (TInt)(sizeof(cfg2) / sizeof(cfg2[0])); ++i)
			{ TInt w = WrReg(cfg2[i][0], cfg2[i][1]); if (w != EQupOk) { ++errs; lastErr = w; } }

		// Read back row / col-low / cmd to verify writes landed (shown continuously in live slot 2's cfg field).
		unsigned char regRow = RKpcRow, rowRb = 0, colLo = 0, cmdRb = 0;
		AthenaQupWriteRead(KQupPhys, KAddr, &regRow, 1, &rowRb, 1);
		unsigned char regCol = RKpcCol;
		AthenaQupWriteRead(KQupPhys, KAddr, &regCol, 1, &colLo, 1);
		unsigned char regCmd = RKpcCmd;
		AthenaQupWriteRead(KQupPhys, KAddr, &regCmd, 1, &cmdRb, 1);
		KbCfgRow = rowRb; KbCfgCol = colLo; KbCfgCmd = cmdRb;
		Kern::Printf("[kbd] config done: wr_errs=%d last=%d row=%02x col=%02x cmd=%02x",
			errs, lastErr, rowRb, colLo, cmdRb);

		{
		KbPollDfc.SetDfcQ(KbdQ);
		KbHideDfc.SetDfcQ(KbdQ);
		KbPolling = ETrue;
		KbPollTimer.OneShot(NKern::TimerTicks(KPollMs));
		KbHideTimer.OneShot(NKern::TimerTicks(KOverlayHideMs));
		KbPollDfc.Add();									// run first poll immediately to update live slot 2
		}
		KbBringUpDone = ETrue;
		NKern::ThreadLeaveCS();
		}

static TDfc KbBringUpDfc(KbBringUpDfcFn, NULL, 1);

void A64StartKeys()
	{
	_LIT(KName, "KbdQ");
	TInt r = Kern::DynamicDfcQCreate(KbdQ, 24, KName);
	if (r != KErrNone)
		{
		Kern::Printf("[kbd] no DFC queue: %d", r);
		return;
		}
	KbBringUpDfc.SetDfcQ(KbdQ);
	KbBringUpDfc.Enque();
	}

static TA64DevState KbdStatus(TDes8& aDetail)
	{
	if (KbPolling)
		{
		A64Device_Format(aDetail, "STMPE1801 @0x40 chip-id %02x, 35-key matrix polled %d ms; keys %d, ev %d, drop %d, err %d%s",
			KbChipId & 0xff, KPollMs, KbKeysDown, KbEventsPosted, KbDropped, KbErrors, FnHeld() ? ", Fn held" : "");
		return KbErrors ? EA64DevPartial : EA64DevOk;
		}
	if (KbBringUpDone)
		{
		A64Device_Format(aDetail, "not running: bus init %d, chip id %d (r/a err %d)", KbBusInit, KbChipId, KbErrors);
		return KbChipId >= 0 ? EA64DevOff : EA64DevAbsent;
		}
	A64Device_Format(aDetail, "STMPE bring-up queued/running");
	return EA64DevStarting;
	}
A64_DEVICE("kbd", "Physical QWERTY keyboard (STMPE)", "athena_kbd", KbdStatus);
