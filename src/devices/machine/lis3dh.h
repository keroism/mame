// license:BSD-3-Clause
// copyright-holders:keroism
/***************************************************************************

    ST LIS3DH 3-axis accelerometer
    Silan SC7A20H 3-axis accelerometer

***************************************************************************/

#ifndef MAME_MACHINE_LIS3DH_H
#define MAME_MACHINE_LIS3DH_H

#pragma once


class lis3dh_device : public device_t
{
public:
	lis3dh_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock = 0);

	// the SA0 pin selects I2C address 0x18 (low) or 0x19 (high)
	void set_sa0(int state) { m_address = state ? 0x19 : 0x18; }

	// acceleration along each axis in milli-g, signed, read at the output
	// data rate
	auto x_in() { return m_accel_in[0].bind(); }
	auto y_in() { return m_accel_in[1].bind(); }
	auto z_in() { return m_accel_in[2].bind(); }

	auto int1_cb() { return m_int1_cb.bind(); }

	// I2C interface
	void write_scl(int state);
	void write_sda(int state);
	int read_sda() { return m_sda_out; }

	// SPI interface (4 wires), a byte at a time; read the byte shifted out
	// after writing the one shifted in
	void spi_cs_w(int state);
	void spi_w(u8 data);
	u8 spi_r() { return m_spi_out; }

protected:
	lis3dh_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock);

	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

	virtual u32 data_rate() const;
	virtual s16 to_output(s16 mg) const;
	virtual u8 spi_address(u8 command) const { return command & 0x3f; }
	virtual u8 read_reg(u8 reg);
	virtual void write_reg(u8 reg, u8 data);

	s16 output(int axis) const { return m_out[axis]; }

	u8 m_regs[0x80];

private:
	enum : u8
	{
		STATE_IDLE,
		STATE_ADDRESS,
		STATE_SUBADDRESS,
		STATE_DATA_IN,
		STATE_DATA_OUT
	};

	enum : u8
	{
		SPI_IDLE,
		SPI_COMMAND,
		SPI_WRITE,
		SPI_READ
	};

	TIMER_CALLBACK_MEMBER(sample_tick);

	void start_sampling();
	bool fifo_enabled() const;
	u8 fifo_mode() const;
	bool fifo_watermark() const;
	void fifo_reset();
	void fifo_pop();
	void load_outputs(const s16 *sample);
	void update_int1();
	void advance_pointer();
	bool receive_byte(u8 data);

	devcb_read16::array<3> m_accel_in;
	devcb_write_line m_int1_cb;

	emu_timer *m_sample_timer;

	u8 m_address;

	s16 m_out[3];         // output registers
	s16 m_held[3];        // newest sample for axes held by block data update
	bool m_hold[3];       // an axis' low byte was read with block data update on
	bool m_held_valid[3];
	s16 m_fifo[32][3];
	u8 m_fifo_head;
	u8 m_fifo_count;
	bool m_fifo_overrun;
	int m_int1;

	// I2C
	u8 m_state;
	u8 m_bits;
	u8 m_shift;
	u8 m_pointer;
	bool m_autoinc;
	bool m_acking;      // the acknowledge clock under way is ours
	bool m_master_ack;
	int m_scl;
	int m_sda;
	int m_sda_out;

	// SPI
	u8 m_spi_state;
	u8 m_spi_out;
};


class sc7a20h_device : public lis3dh_device
{
public:
	sc7a20h_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock = 0);

protected:
	virtual void device_reset() override ATTR_COLD;

	virtual u32 data_rate() const override;
	virtual s16 to_output(s16 mg) const override;
	virtual u8 spi_address(u8 command) const override;
	virtual u8 read_reg(u8 reg) override;
	virtual void write_reg(u8 reg, u8 data) override;
};

DECLARE_DEVICE_TYPE(LIS3DH, lis3dh_device)
DECLARE_DEVICE_TYPE(SC7A20H, sc7a20h_device)

#endif // MAME_MACHINE_LIS3DH_H
