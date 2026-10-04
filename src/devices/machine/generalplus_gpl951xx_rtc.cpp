// license:BSD-3-Clause
// copyright-holders:David Haywood

#include "emu.h"
#include "generalplus_gpl951xx_rtc.h"

#define LOG_RTC (1U << 1)

#define VERBOSE     (LOG_RTC)

#include "logmacro.h"

DEFINE_DEVICE_TYPE(GPL951XX_RTC, gpl951xx_rtc_device, "gpl951xx_rtc", "GPL951XX Real Time Clock")

gpl951xx_rtc_device::gpl951xx_rtc_device(const machine_config &mconfig, const char *tag, device_t *owner, uint32_t clock) :
	device_t(mconfig, GPL951XX_RTC, tag, owner, clock),
	device_memory_interface(mconfig, *this),
	m_space_config("rtc", ENDIANNESS_LITTLE, 8, 8, 0, address_map_constructor(FUNC(gpl951xx_rtc_device::rtc_regs), this)),
	m_updateirqs_cb(*this)
{
}

device_memory_interface::space_config_vector gpl951xx_rtc_device::memory_space_config() const
{
	return space_config_vector {
		std::make_pair(0, &m_space_config)
	};
}

inline uint8_t gpl951xx_rtc_device::readbyte(offs_t address)
{
	return space().read_byte(address);
}

inline void gpl951xx_rtc_device::writebyte(offs_t address, uint8_t data)
{
	space().write_byte(address, data);
}

void gpl951xx_rtc_device::device_start()
{
	save_item(NAME(m_rtc_addr));
	save_item(NAME(m_read_dat));
	save_item(NAME(m_write_dat));

	save_item(NAME(m_reg40));
	save_item(NAME(m_reg50));

	save_item(NAME(m_loadcnt));
	save_item(NAME(m_alarmdat));
	save_item(NAME(m_timerval));

	save_item(NAME(m_reg00));
	save_item(NAME(m_reg02));

	// not on reset? (should be saved as NV?)
	// Rtcclken and Timerdir come up set, so the macro counts up by default
	m_reg00 = 0x05;
	// the reliable code reads back as 0 after the RTC macro has lost power
	m_reg02 = 0;
	m_loadcnt = 0;
	m_alarmdat = 0;
	m_timerval = 0;
}

void gpl951xx_rtc_device::device_reset()
{
	m_rtc_addr = 0;
	m_read_dat = 0;
	m_write_dat = 0;

	m_reg40 = 0;
	m_reg50 = 0;
}

// Reg00
//
// 4  Busy     - a write to the counter registers has not reached the 32kHz
//               domain yet, write 1 to clear (the titles only ever poll it)
// 3  swreset  - 1: reset RTC_APR_Core
// 2  Timerdir - 1: count up, 0: count down (comes up set)
// 1  Rtcrst   - 1: reset the analog circuit
// 0  Rtcclken - RTC macro clock enable (comes up set)

u8 gpl951xx_rtc_device::reg00_r()
{
	LOGMASKED(LOG_RTC, "%s: gpl951xx_rtc_device::reg00_r\n", machine().describe_context());
	// none of the titles write this register, they only poll Busy in a tight
	// loop after every macro write the way the SDK's RTC_CheckRTCBusy does, so
	// it has to read back clear
	return m_reg00 & 0x0f;
}

void gpl951xx_rtc_device::reg00_w(u8 data)
{
	LOGMASKED(LOG_RTC, "%s: gpl951xx_rtc_device::reg00_w %02x\n", machine().describe_context(), data);
	m_reg00 = data;
}

// Reg01
//
// 1  Strong - the STRONG output pin value
// 0  RRP    - OSC enhance mode, comes up set

u8 gpl951xx_rtc_device::reg01_r()
{
	LOGMASKED(LOG_RTC, "%s: gpl951xx_rtc_device::reg01_r\n", machine().describe_context());
	return 0x01;
}

// Reg02
//
// 'reliable'

u8 gpl951xx_rtc_device::reg02_r()
{
	LOGMASKED(LOG_RTC, "%s: gpl951xx_rtc_device::reg02_r\n", machine().describe_context());
	return m_reg02;
}

void gpl951xx_rtc_device::reg02_w(u8 data)
{
	LOGMASKED(LOG_RTC, "%s: gpl951xx_rtc_device::reg02_w %02x\n", machine().describe_context(), data);
	m_reg02 = data;
}

// Reg40
//
// 3  HalfSecint
// 2  Rtcwakeup
// 1  Alarmint
// 0  Secint

u8 gpl951xx_rtc_device::reg40_r()
{
	LOGMASKED(LOG_RTC, "%s: gpl951xx_rtc_device::reg40_r\n", machine().describe_context());
	return m_reg40 & 0x0f;
}

void gpl951xx_rtc_device::reg40_w(u8 data)
{
	LOGMASKED(LOG_RTC, "%s: gpl951xx_rtc_device::reg40_w %02x\n", machine().describe_context(), data);
	// a flag is cleared by writing 0 to it: the SDK writes 0xf0 to clear all of
	// them before enabling the interrupts it wants, while the titles' second
	// interrupt handler writes 0xfe to acknowledge just Secint
	m_reg40 &= data & 0x0f;
	m_updateirqs_cb(1);
}

// Reg50
//
// 3  HalfSecint_en
// 2  Rtcwakeup_en
// 1  Alarmint_en
// 0  Secint_en

u8 gpl951xx_rtc_device::reg50_r()
{
	LOGMASKED(LOG_RTC, "%s: gpl951xx_rtc_device::reg50_r\n", machine().describe_context());
	return m_reg50;
}

void gpl951xx_rtc_device::reg50_w(u8 data)
{
	LOGMASKED(LOG_RTC, "%s: gpl951xx_rtc_device::reg50_w %02x\n", machine().describe_context(), data);
	m_reg50 = data;
	m_updateirqs_cb(1);
}

void gpl951xx_rtc_device::loadcnt_w(offs_t offset, u8 data)
{
	u64 bits = (u64)0xff << (8 * offset);
	u64 databits = (u64)data << (8 * offset);
	m_loadcnt = m_loadcnt & ~bits;
	m_loadcnt |= databits;

	LOGMASKED(LOG_RTC, "%s: gpl951xx_rtc_device::loadcnt_w (offset %02x) %02x (loadcnt is now %08x%08x)\n", machine().describe_context(), offset, data, (u32)(m_loadcnt >> 32), (u32)(m_loadcnt & 0xffffffff));

	// TODO: not sure this is how it's reloaded
	if (offset == 5)
		m_timerval = m_loadcnt;
}

void gpl951xx_rtc_device::alarmdat_w(offs_t offset, u8 data)
{
	u64 bits = (u64)0xff << (8 * offset);
	u64 databits = (u64)data << (8 * offset);
	m_alarmdat = m_alarmdat & ~bits;
	m_alarmdat |= databits;

	LOGMASKED(LOG_RTC, "%s: gpl951xx_rtc_device::alarmdat_w (offset %02x) %02x (alarmdat is now %08x%08x)\n", machine().describe_context(), offset, data, (u32)(m_alarmdat >> 32), (u32)(m_alarmdat & 0xffffffff));
}

u8 gpl951xx_rtc_device::timerval_r(offs_t offset)
{
	LOGMASKED(LOG_RTC, "%s: gpl951xx_rtc_device::timerval_r (offset %02x)\n", machine().describe_context(), offset);
	return m_timerval >> (offset * 8);
}

void gpl951xx_rtc_device::rtc_regs(address_map &map)
{
	if (!has_configured_map(0))
	{
		map(0x00, 0x00).rw(FUNC(gpl951xx_rtc_device::reg00_r), FUNC(gpl951xx_rtc_device::reg00_w));
		map(0x01, 0x01).r(FUNC(gpl951xx_rtc_device::reg01_r));
		map(0x02, 0x02).rw(FUNC(gpl951xx_rtc_device::reg02_r), FUNC(gpl951xx_rtc_device::reg02_w));

		map(0x10, 0x15).w(FUNC(gpl951xx_rtc_device::loadcnt_w));
		map(0x20, 0x25).w(FUNC(gpl951xx_rtc_device::alarmdat_w));
		map(0x30, 0x35).r(FUNC(gpl951xx_rtc_device::timerval_r));

		map(0x40, 0x40).rw(FUNC(gpl951xx_rtc_device::reg40_r), FUNC(gpl951xx_rtc_device::reg40_w));
		map(0x50, 0x50).rw(FUNC(gpl951xx_rtc_device::reg50_r), FUNC(gpl951xx_rtc_device::reg50_w));
		// 0x80 - 0x8f reserved
		map(0x90, 0xff).ram();
	}
}


u16 gpl951xx_rtc_device::rtc_readdata_r()
{
	LOGMASKED(LOG_RTC, "%s: rtc_readdata_r\n", machine().describe_context());
	return m_read_dat;
}

// 15-1  unused
//  0    RDY
u16 gpl951xx_rtc_device::rtc_ready_r()
{
	LOGMASKED(LOG_RTC, "%s: rtc_ready_r\n", machine().describe_context());
	return 0x0001;
}


// 15-1  unused
//  0    SIEN    (Serial interface enabled)
void gpl951xx_rtc_device::rtc_ctrl_w(u16 data)
{
	LOGMASKED(LOG_RTC, "%s: rtc_ctrl_w %04x\n", machine().describe_context(), data);
}

void gpl951xx_rtc_device::rtc_addr_w(u16 data)
{
	LOGMASKED(LOG_RTC, "%s: rtc_addr_w %04x\n", machine().describe_context(), data);
	m_rtc_addr = data & 0xff;
}

void gpl951xx_rtc_device::rtc_writedata_w(u16 data)
{
	LOGMASKED(LOG_RTC, "%s: rtc_writedata_w %04x\n", machine().describe_context(), data);
	m_write_dat = data;
}

// 15-2 unused
//  1   Read Request
//  0   Write Request
void gpl951xx_rtc_device::rtc_request_w(u16 data)
{
	LOGMASKED(LOG_RTC, "%s: rtc_request_w %04x\n", machine().describe_context(), data);
	if (data & 1)
		writebyte(m_rtc_addr, m_write_dat);
	if (data & 2)
		m_read_dat = readbyte(m_rtc_addr);
}

void gpl951xx_rtc_device::set_flags(u8 flags)
{
	m_reg40 |= flags;
	if (irq_pending())
		m_updateirqs_cb(1);
}

TIMER_DEVICE_CALLBACK_MEMBER( gpl951xx_rtc_device::rtc_cb )
{
	// the timer counts the 32768Hz clock directly (the SDK programs an alarm
	// of N seconds as N * 32768 counts), so the half-second and second
	// interrupts fall out of the counter crossing those boundaries
	m_timerval = (m_timerval + 1) & 0xffffffffffffULL;

	u8 flags = 0;
	if ((m_timerval & 0x3fff) == 0)
		flags |= 0x08; // HalfSecint
	if ((m_timerval & 0x7fff) == 0)
		flags |= 0x01; // Secint
	// the alarm register has no low byte (the SDK writes bits 47:8 to 0x21-0x25)
	if ((m_timerval & 0xff) == 0 && (m_timerval >> 8) == (m_alarmdat >> 8))
		flags |= 0x02; // Alarmint

	if (flags)
		set_flags(flags);
}

void gpl951xx_rtc_device::device_add_mconfig(machine_config &config)
{
	TIMER(config, "rtc_timer").configure_periodic(FUNC(gpl951xx_rtc_device::rtc_cb), attotime::from_hz(32768));
}
