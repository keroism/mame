// license:BSD-3-Clause
// copyright-holders:keroism
#ifndef MAME_MACHINE_GENERALPLUS_GPCE5_SOC_H
#define MAME_MACHINE_GENERALPLUS_GPCE5_SOC_H

#pragma once

#include "cpu/unsp/unsp.h"
#include "sound/dac.h"
#include "sound/mixer.h"


class generalplus_gpce5_device : public unsp_20_device, public device_mixer_interface
{
public:
	template <typename T>
	generalplus_gpce5_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock, T &&spirom_tag)
		: generalplus_gpce5_device(mconfig, tag, owner, clock)
	{
		m_spirom.set_tag(std::forward<T>(spirom_tag));
	}

	generalplus_gpce5_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	// levels of the pins driven as outputs, with the mask telling which are
	template <unsigned Port> auto port_out() { return m_port_out[Port].bind(); }

	// SPI1, for the flash that also holds the program
	auto spi1_cs() { return m_spi1_cs_cb.bind(); }
	auto spi1_tx() { return m_spi1_tx.bind(); }
	auto spi1_rx() { return m_spi1_rx.bind(); }

	// SPI2, chip selects are GPIO
	auto spi2_tx() { return m_spi2_tx.bind(); }
	auto spi2_rx() { return m_spi2_rx.bind(); }

	// comparator ADC inputs in millivolts, 0 is IOA11 and 4 is IOA7
	template <unsigned Channel> auto adc_in() { return m_adc_in[Channel].bind(); }

	// duty of the PWM outputs on IOA0-8, from 0 to 256
	template <unsigned Channel> auto pwm_out() { return m_pwm_out[Channel].bind(); }

	// external level on a pin
	template <unsigned Bit> void porta_w(int state) { set_pin(0, Bit, state); }
	template <unsigned Bit> void portb_w(int state) { set_pin(1, Bit, state); }
	template <unsigned Bit> void portc_w(int state) { set_pin(2, Bit, state); }

	// a finger on the touch pad connected to a pin
	template <unsigned Bit> void porta_touch_w(int state) { set_touch(0, Bit, state); }
	template <unsigned Bit> void portb_touch_w(int state) { set_touch(1, Bit, state); }

protected:
	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;
	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;

private:
	static constexpr unsigned PORTS = 3;
	static constexpr unsigned TIMERS = 3;
	static constexpr unsigned DMA_CHANNELS = 2;
	static constexpr unsigned SPI_FIFO_DEPTH = 8;
	static constexpr unsigned PWM_CHANNELS = 9;

	struct gpio_port
	{
		u16 buffer;
		u16 direction;
		u16 attribute;
		u16 wakeup_mask;
		u16 pins;           // external levels
		u16 output;         // last level and direction reported
		u16 output_mask;
	};

	struct timer_channel
	{
		u16 data;
		u16 count;          // at the base time
		attotime base;
	};

	struct dma_channel
	{
		u16 ctrl0;
		u16 ctrl1;
		u16 count;
		u16 source;
		u16 dest;
		bool busy;
	};

	struct spi_port
	{
		u16 ctrl;
		u16 tx_status;
		u16 rx_status;
		u16 misc;
		u16 man_ctrl;
		u8 rx_fifo[SPI_FIFO_DEPTH];
		u8 rx_count;
		attotime tx_end;    // when the last byte written is out
	};

	void internal_map(address_map &map) ATTR_COLD;

	void load_boot_block();

	u16 flash_window_r(offs_t offset);

	u16 port_reg_r(offs_t offset);
	void port_reg_w(offs_t offset, u16 data);
	u16 wakeup_mask_r(offs_t offset);
	void wakeup_mask_w(offs_t offset, u16 data);
	u16 io_ctrl_r();
	void io_ctrl_w(u16 data);

	u16 timer_r(offs_t offset);
	void timer_w(offs_t offset, u16 data);
	u16 timer_ctrl_r();
	void timer_ctrl_w(u16 data);

	u16 pwm_ctrl_r(offs_t offset);
	void pwm_ctrl_w(offs_t offset, u16 data);

	u16 system_clock_r();
	void system_clock_w(u16 data);
	void system_reset_w(u16 data);
	u16 reset_lvd_ctrl_r();
	void reset_lvd_ctrl_w(u16 data);
	void timebase_clear_w(u16 data);
	void watchdog_clear_w(u16 data);
	void system_sleep_w(u16 data);
	u16 cache_ctrl_r();
	void cache_ctrl_w(u16 data);

	template <unsigned Channel> u16 audio_data_r();
	template <unsigned Channel> void audio_data_w(u16 data);
	template <unsigned Reg> u16 audio_ctrl_r();
	template <unsigned Reg> void audio_ctrl_w(u16 data);

	template <unsigned Which> u16 int_ctrl_r();
	template <unsigned Which> void int_ctrl_w(u16 data);
	template <unsigned Which> u16 int_status_r();
	template <unsigned Which> void int_status_w(u16 data);
	template <unsigned Which> u16 fiq_sel_r();
	template <unsigned Which> void fiq_sel_w(u16 data);

	u16 adc_ctrl0_r();
	void adc_ctrl0_w(u16 data);
	u16 adc_ctrl1_r();
	void adc_ctrl1_w(u16 data);
	u16 adc_status_r();
	void adc_status_w(u16 data);
	u16 adc_data_r();

	template <unsigned Which> u16 spi_ctrl_r();
	template <unsigned Which> void spi_ctrl_w(u16 data);
	template <unsigned Which> u16 spi_tx_status_r();
	template <unsigned Which> void spi_tx_status_w(u16 data);
	template <unsigned Which> void spi_tx_data_w(u16 data);
	template <unsigned Which> u16 spi_rx_status_r();
	template <unsigned Which> void spi_rx_status_w(u16 data);
	template <unsigned Which> u16 spi_rx_data_r();
	template <unsigned Which> u16 spi_misc_r();
	template <unsigned Which> void spi_misc_w(u16 data);
	template <unsigned Which> u16 spi_man_ctrl_r();
	template <unsigned Which> void spi_man_ctrl_w(u16 data);
	u16 spi_bank_r();
	void spi_bank_w(u16 data);

	u16 dma_intsts_r();
	void dma_intsts_w(u16 data);
	template <unsigned Channel> u16 dma_r(offs_t offset);
	template <unsigned Channel> void dma_w(offs_t offset, u16 data);

	void uart_data_w(u16 data);
	u16 uart_status_r();

	u16 touch_ctrl_r(offs_t offset);
	void touch_ctrl_w(offs_t offset, u16 data);
	u16 touch_timer_r(offs_t offset);
	void touch_timer_w(offs_t offset, u16 data);
	u16 touch_capture_r();

	u16 other_r(offs_t offset);
	void other_w(offs_t offset, u16 data);

	void set_pin(unsigned port, unsigned bit, int state);
	void set_touch(unsigned port, unsigned bit, int state);
	void update_port(unsigned port);
	void update_spi1_cs();
	u32 spi_byte_clocks(unsigned which) const;
	unsigned spi_tx_pending(unsigned which) const;
	void spi_transfer(unsigned which, u8 data);

	void raise_interrupt(unsigned which, u16 mask);
	void update_interrupts();

	u32 timer_clock(unsigned which) const;
	u16 timer_count(unsigned which) const;
	void timer_run(unsigned which, u16 count);
	void timers_hold();
	void timers_run();

	void update_dac(unsigned channel);
	void adc_start();
	void dma_start(unsigned channel);
	void dma_stop(unsigned channel);
	u32 touch_clock(unsigned select) const;
	void touch_start();

	TIMER_CALLBACK_MEMBER(timer_overflow);
	TIMER_CALLBACK_MEMBER(timebase_tick);
	TIMER_CALLBACK_MEMBER(adc_done);
	TIMER_CALLBACK_MEMBER(dma_done);
	TIMER_CALLBACK_MEMBER(touch_done);
	TIMER_CALLBACK_MEMBER(software_reset);

	required_shared_ptr<u16> m_ram;
	required_region_ptr<u16> m_spirom;
	required_device_array<dac_word_interface, 2> m_dac;

	devcb_write16::array<PORTS> m_port_out;
	devcb_write_line m_spi1_cs_cb;
	devcb_write8 m_spi1_tx;
	devcb_read8 m_spi1_rx;
	devcb_write8 m_spi2_tx;
	devcb_read8 m_spi2_rx;
	devcb_read16::array<5> m_adc_in;
	devcb_write16::array<PWM_CHANNELS> m_pwm_out;

	emu_timer *m_overflow_timer[TIMERS];
	emu_timer *m_timebase_timer;
	emu_timer *m_adc_timer;
	emu_timer *m_dma_timer[DMA_CHANNELS];
	emu_timer *m_touch_timer;

	gpio_port m_port[PORTS];
	timer_channel m_timer[TIMERS];
	dma_channel m_dma[DMA_CHANNELS];
	spi_port m_spi[2];

	u16 m_other_regs[0x100];
	u16 m_io_ctrl;
	u16 m_timer_ctrl;
	u16 m_pwm_ctrl[PWM_CHANNELS];
	u16 m_system_clock;
	u16 m_reset_lvd_ctrl;
	u16 m_cache_ctrl;
	u16 m_audio_ctrl[4];
	u16 m_audio_data[2];
	u16 m_int_ctrl[2];
	u16 m_int_status[2];
	u16 m_fiq_sel[2];
	u16 m_adc_ctrl0;
	u16 m_adc_ctrl1;
	u16 m_adc_status;
	u16 m_adc_data;
	u16 m_spi_bank;
	u16 m_dma_intsts;
	u16 m_touch_pads[2];    // pads with a finger on them
	u16 m_touch_ctrl[2];
	u16 m_touch_data[2];    // timers A and B of the touch block
	u16 m_touch_count[2];
	u16 m_touch_capture;
	u16 m_timebase;
	u8 m_spi1_cs;
	bool m_software_reset;
	bool m_sleeping;
};

DECLARE_DEVICE_TYPE(GPCE5, generalplus_gpce5_device)

#endif // MAME_MACHINE_GENERALPLUS_GPCE5_SOC_H
