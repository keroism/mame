// license:BSD-3-Clause
// copyright-holders:keroism
/***************************************************************************

    ST LIS3DH 3-axis accelerometer
    Silan SC7A20H 3-axis accelerometer

    The LIS2DH and LIS2DH12 share the registers of the LIS3DH. The SC7A20H is
    nearly compatible: it differs in its identification, output data rates and
    sensitivity, always gives 12 bits, and has a second set of registers from
    40h. The SPI interface only has 6 address bits, a register selects the set
    it accesses.

    The acceleration is sampled at the output data rate and converted at the
    low power (8 bit), normal (10 bit) or high resolution (12 bit) setting
    and full scale, left justified, with the sensitivities in the datasheet.
    With both the low power and high resolution bits set, which the
    datasheet doesn't allow but tamasmrt does, low power is taken.

    Emulated:
    - output data rates and power down, axis enables
    - data available and overrun status, block data update
    - the 32 level FIFO in bypass, FIFO, stream and stream to FIFO modes
      (the trigger is never raised, so stream to FIFO acts as stream), with
      its watermark and overrun flags
    - INT1 on data ready, FIFO watermark and FIFO overrun, active high or low
    - register auto increment when bit 7 of the sub-address (bit 6 of the
      first byte with SPI) is set, wrapping from OUT_Z_H back to OUT_X_L while
      the FIFO is in use, as burst reads of the FIFO rely on

    Not emulated:
    - the 3 wire SPI interface
    - oversampling, the low pass filter and FIFO_DATA of the SC7A20H
    - the auxiliary ADC and the temperature sensor (they read 0)
    - the inertial interrupt generators, click detection, sleep to wake,
      the high pass filter and INT2

***************************************************************************/

#include "emu.h"
#include "lis3dh.h"

#define LOG_I2C    (1U << 1)
#define LOG_REG    (1U << 2)
#define LOG_SPI    (1U << 3)

#define VERBOSE (0)
#include "logmacro.h"


DEFINE_DEVICE_TYPE(LIS3DH, lis3dh_device, "lis3dh", "ST LIS3DH 3-axis accelerometer")
DEFINE_DEVICE_TYPE(SC7A20H, sc7a20h_device, "sc7a20h", "Silan SC7A20H 3-axis accelerometer")

namespace {

enum : u8
{
	REG_STATUS_AUX = 0x07,
	REG_WHO_AM_I   = 0x0f,
	REG_CTRL0      = 0x1e,
	REG_CTRL1      = 0x20,
	REG_CTRL3      = 0x22,
	REG_CTRL4      = 0x23,
	REG_CTRL5      = 0x24,
	REG_CTRL6      = 0x25,
	REG_STATUS     = 0x27,
	REG_OUT_X_L    = 0x28,
	REG_OUT_Z_H    = 0x2d,
	REG_FIFO_CTRL  = 0x2e,
	REG_FIFO_SRC   = 0x2f,
	REG_INT1_SRC   = 0x31,
	REG_INT2_SRC   = 0x35,
	REG_CLICK_SRC  = 0x39,

	// SC7A20H
	REG_SPI_CTRL   = 0x0e,
	REG_OUT_X_NEW  = 0x61,
	REG_OUT_Z_NEW  = 0x65,
	REG_SOFT_RESET = 0x68,
	REG_VERSION    = 0x70
};

} // anonymous namespace


lis3dh_device::lis3dh_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock) :
	lis3dh_device(mconfig, LIS3DH, tag, owner, clock)
{
}

lis3dh_device::lis3dh_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock) :
	device_t(mconfig, type, tag, owner, clock),
	m_accel_in(*this, 0),
	m_int1_cb(*this),
	m_sample_timer(nullptr),
	m_address(0x18)
{
}

void lis3dh_device::device_start()
{
	m_sample_timer = timer_alloc(FUNC(lis3dh_device::sample_tick), this);

	save_item(NAME(m_regs));
	save_item(NAME(m_out));
	save_item(NAME(m_held));
	save_item(NAME(m_hold));
	save_item(NAME(m_held_valid));
	save_item(NAME(m_fifo));
	save_item(NAME(m_fifo_head));
	save_item(NAME(m_fifo_count));
	save_item(NAME(m_fifo_overrun));
	save_item(NAME(m_int1));
	save_item(NAME(m_state));
	save_item(NAME(m_bits));
	save_item(NAME(m_shift));
	save_item(NAME(m_pointer));
	save_item(NAME(m_autoinc));
	save_item(NAME(m_acking));
	save_item(NAME(m_master_ack));
	save_item(NAME(m_scl));
	save_item(NAME(m_sda));
	save_item(NAME(m_sda_out));
	save_item(NAME(m_spi_state));
	save_item(NAME(m_spi_out));

	m_int1 = 0;
}

void lis3dh_device::device_reset()
{
	std::fill(std::begin(m_regs), std::end(m_regs), 0);
	m_regs[REG_WHO_AM_I] = 0x33;
	m_regs[REG_CTRL0] = 0x10;
	m_regs[REG_CTRL1] = 0x07;

	for (int i = 0; i < 3; i++)
	{
		m_out[i] = 0;
		m_held[i] = 0;
		m_hold[i] = false;
		m_held_valid[i] = false;
	}
	fifo_reset();
	m_sample_timer->adjust(attotime::never);

	m_state = STATE_IDLE;
	m_bits = 0;
	m_shift = 0;
	m_pointer = 0;
	m_autoinc = false;
	m_acking = false;
	m_master_ack = false;
	m_scl = 1;
	m_sda = 1;
	m_sda_out = 1;

	m_spi_state = SPI_IDLE;
	m_spi_out = 0xff;

	update_int1();
}


//**************************************************************************
//  SAMPLING
//**************************************************************************

u32 lis3dh_device::data_rate() const
{
	static const u32 rates[10] = { 0, 1, 10, 25, 50, 100, 200, 400, 1620, 1344 };

	const u8 odr = m_regs[REG_CTRL1] >> 4;
	const bool lowpower = BIT(m_regs[REG_CTRL1], 3);
	if (odr == 9 && lowpower)
		return 5376;

	return (odr < 10) ? rates[odr] : 0;
}

void lis3dh_device::start_sampling()
{
	const u32 rate = data_rate();
	if (rate)
		m_sample_timer->adjust(attotime::from_hz(rate), 0, attotime::from_hz(rate));
	else
		m_sample_timer->adjust(attotime::never);
}

s16 lis3dh_device::to_output(s16 mg) const
{
	// mg per digit at each full scale (2g, 4g, 8g, 16g)
	static const int lp_mg[4] = { 16, 32, 64, 192 };
	static const int normal_mg[4] = { 4, 8, 16, 48 };
	static const int hr_mg[4] = { 1, 2, 4, 12 };

	const int fs = BIT(m_regs[REG_CTRL4], 4, 2);
	int bits;
	int sensitivity;
	if (BIT(m_regs[REG_CTRL1], 3))
	{
		bits = 8;
		sensitivity = lp_mg[fs];
	}
	else if (BIT(m_regs[REG_CTRL4], 3))
	{
		bits = 12;
		sensitivity = hr_mg[fs];
	}
	else
	{
		bits = 10;
		sensitivity = normal_mg[fs];
	}

	const int limit = 1 << (bits - 1);
	const int digits = std::clamp(mg / sensitivity, -limit, limit - 1);
	return s16(digits * (1 << (16 - bits)));
}

TIMER_CALLBACK_MEMBER(lis3dh_device::sample_tick)
{
	const u8 enables = m_regs[REG_CTRL1] & 0x07;
	if (!enables)
		return;

	s16 sample[3];
	for (int i = 0; i < 3; i++)
		sample[i] = BIT(enables, i) ? to_output(s16(m_accel_in[i]())) : 0;

	if (fifo_enabled())
	{
		if (m_fifo_count == 32)
		{
			m_fifo_overrun = true;
			if (fifo_mode() == 1)
			{
				// FIFO mode stops collecting once full
				update_int1();
				return;
			}

			// stream mode drops the oldest sample
			m_fifo_head = (m_fifo_head + 1) & 31;
			m_fifo_count--;
		}

		s16 *const slot = m_fifo[(m_fifo_head + m_fifo_count) & 31];
		for (int i = 0; i < 3; i++)
			slot[i] = sample[i];
		m_fifo_count++;
		if (m_fifo_count == 32)
			m_fifo_overrun = true;
	}
	else
	{
		load_outputs(sample);

		u8 &status = m_regs[REG_STATUS];
		status |= (status & enables) << 4; // overrun for axes not read yet
		status |= enables;
		status |= 0x08;
		if (status & 0x70)
			status |= 0x80;
	}

	update_int1();
}

void lis3dh_device::load_outputs(const s16 *sample)
{
	const bool bdu = BIT(m_regs[REG_CTRL4], 7);
	for (int i = 0; i < 3; i++)
	{
		if (bdu && m_hold[i])
		{
			// keep the low byte already read matched with its high byte
			m_held[i] = sample[i];
			m_held_valid[i] = true;
		}
		else
		{
			m_out[i] = sample[i];
		}
	}
}


//**************************************************************************
//  FIFO
//**************************************************************************

bool lis3dh_device::fifo_enabled() const
{
	return BIT(m_regs[REG_CTRL5], 6) && fifo_mode();
}

u8 lis3dh_device::fifo_mode() const
{
	return m_regs[REG_FIFO_CTRL] >> 6;
}

bool lis3dh_device::fifo_watermark() const
{
	return m_fifo_count >= (m_regs[REG_FIFO_CTRL] & 0x1f);
}

void lis3dh_device::fifo_reset()
{
	m_fifo_head = 0;
	m_fifo_count = 0;
	m_fifo_overrun = false;
	for (auto &slot : m_fifo)
		std::fill(std::begin(slot), std::end(slot), 0);
}

void lis3dh_device::fifo_pop()
{
	if (!m_fifo_count)
		return;

	for (int i = 0; i < 3; i++)
		m_out[i] = m_fifo[m_fifo_head][i];
	m_fifo_head = (m_fifo_head + 1) & 31;
	m_fifo_count--;
	m_fifo_overrun = false;
	update_int1();
}

void lis3dh_device::update_int1()
{
	const u8 ctrl3 = m_regs[REG_CTRL3];
	bool active;
	if (fifo_enabled())
	{
		active = (BIT(ctrl3, 4) && m_fifo_count) ||
				(BIT(ctrl3, 2) && fifo_watermark()) ||
				(BIT(ctrl3, 1) && m_fifo_overrun);
	}
	else
	{
		active = BIT(ctrl3, 4) && BIT(m_regs[REG_STATUS], 3);
	}

	const int state = (active != BIT(m_regs[REG_CTRL6], 1)) ? 1 : 0;
	if (state != m_int1)
	{
		m_int1 = state;
		m_int1_cb(state);
	}
}


//**************************************************************************
//  REGISTERS
//**************************************************************************

u8 lis3dh_device::read_reg(u8 reg)
{
	if (reg >= 0x40)
		return 0;

	if (reg == REG_STATUS && fifo_enabled())
		return m_fifo_count ? (m_fifo_overrun ? 0xff : 0x0f) : 0x00;

	if (reg == REG_FIFO_SRC)
	{
		u8 data = std::min<u8>(m_fifo_count, 31);
		if (fifo_enabled() && fifo_watermark())
			data |= 0x80;
		if (m_fifo_overrun)
			data |= 0x40;
		if (!m_fifo_count)
			data |= 0x20;
		return data;
	}

	if (reg >= REG_OUT_X_L && reg <= REG_OUT_Z_H)
	{
		const int axis = (reg - REG_OUT_X_L) >> 1;
		const bool high = BIT(reg, 0);

		if (fifo_enabled())
		{
			// the FIFO's oldest sample, released once OUT_Z_H is read
			const s16 value = m_fifo_count ? m_fifo[m_fifo_head][axis] : m_out[axis];
			if (reg == REG_OUT_Z_H)
				fifo_pop();
			return high ? u8(u16(value) >> 8) : u8(value);
		}

		const u8 data = high ? u8(u16(m_out[axis]) >> 8) : u8(m_out[axis]);
		if (!high)
		{
			if (BIT(m_regs[REG_CTRL4], 7))
				m_hold[axis] = true;
		}
		else
		{
			m_hold[axis] = false;
			if (m_held_valid[axis])
			{
				m_out[axis] = m_held[axis];
				m_held_valid[axis] = false;
			}

			// reading the high byte takes the axis' new data
			u8 &status = m_regs[REG_STATUS];
			status &= ~(0x11 << axis);
			if (!(status & 0x07))
				status &= ~0x08;
			if (!(status & 0x70))
				status &= ~0x80;
			update_int1();
		}
		return data;
	}

	return m_regs[reg];
}

void lis3dh_device::write_reg(u8 reg, u8 data)
{
	LOGMASKED(LOG_REG, "write %02x = %02x\n", reg, data);

	if (reg >= 0x40)
		return;

	switch (reg)
	{
	case REG_STATUS_AUX:
	case 0x08: case 0x09: case 0x0a: case 0x0b: case 0x0c: case 0x0d: // OUT_ADC
	case REG_WHO_AM_I:
	case REG_STATUS:
	case 0x28: case 0x29: case 0x2a: case 0x2b: case 0x2c: case REG_OUT_Z_H:
	case REG_FIFO_SRC:
	case REG_INT1_SRC:
	case REG_INT2_SRC:
	case REG_CLICK_SRC:
		break;

	case REG_CTRL1:
	{
		const u8 old = m_regs[reg];
		m_regs[reg] = data;
		if ((old ^ data) & 0xf8)
			start_sampling();
		break;
	}

	case REG_CTRL5:
		// BOOT reloads the trimming values and clears itself
		m_regs[reg] = data & 0x7f;
		if (!fifo_enabled())
			fifo_reset();
		update_int1();
		break;

	case REG_FIFO_CTRL:
		m_regs[reg] = data;
		if (!fifo_mode())
			fifo_reset();
		update_int1();
		break;

	default:
		m_regs[reg] = data;
		if (reg == REG_CTRL3 || reg == REG_CTRL6)
			update_int1();
		break;
	}
}

void lis3dh_device::advance_pointer()
{
	if (!m_autoinc)
		return;

	if (m_pointer == REG_OUT_Z_H && fifo_enabled())
		m_pointer = REG_OUT_X_L;
	else
		m_pointer = (m_pointer + 1) & 0x7f;
}


//**************************************************************************
//  I2C
//**************************************************************************

// The register pointer is kept from one transfer to the next, so a read
// may follow a write of the sub-address after a stop as well as after a
// repeated start.

bool lis3dh_device::receive_byte(u8 data)
{
	switch (m_state)
	{
	case STATE_ADDRESS:
		LOGMASKED(LOG_I2C, "address %02x %s\n", data >> 1, BIT(data, 0) ? "read" : "write");
		return (data >> 1) == m_address;

	case STATE_SUBADDRESS:
		m_pointer = data & 0x7f;
		m_autoinc = BIT(data, 7);
		return true;

	case STATE_DATA_IN:
		write_reg(m_pointer, data);
		advance_pointer();
		return true;
	}

	return false;
}

void lis3dh_device::write_sda(int state)
{
	state &= 1;
	if (m_sda == state)
		return;
	m_sda = state;

	if (!m_scl)
		return;

	if (!state)
	{
		// start or repeated start
		m_state = STATE_ADDRESS;
		m_bits = 0;
		m_shift = 0;
	}
	else
	{
		// stop
		m_state = STATE_IDLE;
	}
	m_sda_out = 1;
}

void lis3dh_device::write_scl(int state)
{
	state &= 1;
	if (m_scl == state)
		return;
	m_scl = state;

	if (m_state == STATE_IDLE)
		return;

	if (state)
	{
		// rising edge: the receiver samples SDA
		if (m_bits < 8)
		{
			if (m_state != STATE_DATA_OUT)
				m_shift = (m_shift << 1) | m_sda;
		}
		else if (!m_acking)
		{
			// the master acknowledges each byte it reads but the last
			m_master_ack = !m_sda;
		}
		m_bits++;
		return;
	}

	// falling edge: the transmitter changes SDA
	if (m_bits < 8)
	{
		if (m_state == STATE_DATA_OUT)
			m_sda_out = BIT(m_shift, 7 - m_bits);
		return;
	}

	if (m_bits == 8)
	{
		// a byte is complete, its acknowledge clock follows
		if (m_state == STATE_DATA_OUT)
		{
			m_acking = false;
			m_sda_out = 1;
			return;
		}

		const bool read = BIT(m_shift, 0);
		if (!receive_byte(m_shift))
		{
			m_state = STATE_IDLE;
			m_sda_out = 1;
			return;
		}

		m_acking = true;
		m_sda_out = 0;
		if (m_state == STATE_ADDRESS)
			m_state = read ? STATE_DATA_OUT : STATE_SUBADDRESS;
		else if (m_state == STATE_SUBADDRESS)
			m_state = STATE_DATA_IN;
		return;
	}

	// end of the acknowledge clock
	m_bits = 0;
	m_shift = 0;
	m_sda_out = 1;
	if (m_state == STATE_DATA_OUT)
	{
		if (!m_acking && !m_master_ack)
		{
			// the master has read its last byte, a stop follows
			m_state = STATE_IDLE;
			return;
		}

		m_shift = read_reg(m_pointer);
		advance_pointer();
		m_sda_out = BIT(m_shift, 7);
	}
}


//**************************************************************************
//  SPI
//**************************************************************************

// The first byte after the chip select has the direction in bit 7, high to
// read, and the auto increment in bit 6.

void lis3dh_device::spi_cs_w(int state)
{
	if (state)
		m_spi_state = SPI_IDLE;
	else if (m_spi_state == SPI_IDLE)
		m_spi_state = SPI_COMMAND;
	m_spi_out = 0xff;
}

void lis3dh_device::spi_w(u8 data)
{
	switch (m_spi_state)
	{
	case SPI_COMMAND:
		m_pointer = spi_address(data);
		m_autoinc = BIT(data, 6);
		m_spi_state = BIT(data, 7) ? SPI_READ : SPI_WRITE;
		LOGMASKED(LOG_SPI, "SPI %s %02x\n", BIT(data, 7) ? "read" : "write", m_pointer);
		break;

	case SPI_WRITE:
		write_reg(m_pointer, data);
		advance_pointer();
		break;

	case SPI_READ:
		m_spi_out = read_reg(m_pointer);
		advance_pointer();
		break;
	}
}


//**************************************************************************
//  SC7A20H
//**************************************************************************

sc7a20h_device::sc7a20h_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock) :
	lis3dh_device(mconfig, SC7A20H, tag, owner, clock)
{
}

void sc7a20h_device::device_reset()
{
	lis3dh_device::device_reset();

	m_regs[REG_WHO_AM_I] = 0x11;
	m_regs[REG_CTRL0] = 0x00;
	m_regs[REG_VERSION] = 0x28;
}

u32 sc7a20h_device::data_rate() const
{
	static const u32 rates[12] = { 0, 2, 13, 25, 50, 100, 200, 400, 800, 1480, 2660, 4434 }; // 1.56 and 12.5 rounded

	const u8 odr = m_regs[REG_CTRL1] >> 4;
	return (odr < std::size(rates)) ? rates[odr] : 0;
}

s16 sc7a20h_device::to_output(s16 mg) const
{
	// 1024 digits per g at 2g full scale
	const int fs = BIT(m_regs[REG_CTRL4], 4, 2);
	const int digits = std::clamp((mg * 1024) / (1000 << fs), -2048, 2047);
	return s16(digits * 16);
}

u8 sc7a20h_device::spi_address(u8 command) const
{
	return (command & 0x3f) | (BIT(m_regs[REG_SPI_CTRL], 4) << 6);
}

u8 sc7a20h_device::read_reg(u8 reg)
{
	if (reg < 0x40)
		return lis3dh_device::read_reg(reg);

	// the newest sample again, high bytes first
	if (reg >= REG_OUT_X_NEW && reg <= REG_OUT_Z_NEW + 1)
	{
		const u16 value = output((reg - REG_OUT_X_NEW) >> 1);
		return BIT(reg, 0) ? u8(value >> 8) : u8(value);
	}

	return m_regs[reg];
}

void sc7a20h_device::write_reg(u8 reg, u8 data)
{
	if (reg < 0x40)
	{
		lis3dh_device::write_reg(reg, data);
		return;
	}

	LOGMASKED(LOG_REG, "write %02x = %02x\n", reg, data);
	if (reg == REG_SOFT_RESET && data == 0xa5)
		reset();
}
