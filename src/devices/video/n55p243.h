// license:BSD-3-Clause
// copyright-holders:keroism
/***************************************************************************

    Nyquest N55P243 24 channel LED driver

***************************************************************************/

#ifndef MAME_VIDEO_N55P243_H
#define MAME_VIDEO_N55P243_H

#pragma once


class n55p243_device : public device_t
{
public:
	static constexpr unsigned OUTPUTS = 24;

	n55p243_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock = 0);

	// the register that selects this chip among those on the same bus, set by
	// how its address pin is connected
	void set_select_register(u8 reg) { m_select_register = reg; }

	// duty of an output from 0 to 255, with the output as the offset, called
	// when it changes
	auto output_cb() { return m_output_cb.bind(); }

	// called after the duty of the last output has been written, whether it
	// changes or not, so once for every set of duties written in one go
	auto update_cb() { return m_update_cb.bind(); }

	// whether any of the outputs has its PWM enabled
	auto enable_cb() { return m_enable_cb.bind(); }

	// SPI, a byte at a time; read the byte shifted out after writing the one
	// shifted in
	void cs_w(int state);
	void write(u8 data);
	u8 read() { return m_out; }

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	enum : u8
	{
		STATE_IDLE,
		STATE_COMMAND,
		STATE_WRITE,
		STATE_READ
	};

	u8 read_reg(u8 reg) const;
	void write_reg(u8 reg, u8 data);
	void update_outputs(unsigned first, unsigned count);
	void update_enable();

	devcb_write8 m_output_cb;
	devcb_write_line m_update_cb;
	devcb_write_line m_enable_cb;

	u8 m_select_register;

	u8 m_regs[0x80];
	u8 m_level[OUTPUTS];
	u8 m_enable;
	u8 m_state;
	u8 m_pointer;
	u8 m_out;
	bool m_selected;
};

DECLARE_DEVICE_TYPE(N55P243, n55p243_device)

#endif // MAME_VIDEO_N55P243_H
