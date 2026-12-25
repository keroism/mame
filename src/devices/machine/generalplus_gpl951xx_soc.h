// license:BSD-3-Clause
// copyright-holders:David Haywood

#ifndef MAME_MACHINE_GENERALPLUS_GPL951XX_SOC_H
#define MAME_MACHINE_GENERALPLUS_GPL951XX_SOC_H

#pragma once


#include "cpu/unsp/unsp.h"
#include "machine/timer.h"
#include "sound/dac.h"

#include "screen.h"
#include "emupal.h"

#include "generalplus_gpl_chx.h"
#include "generalplus_gpl_dma.h"
#include "generalplus_gpl_timebase.h"
#include "generalplus_gpl162xx_soc_video.h"
#include "generalplus_gpl951xx_rtc.h"
#include "spg2xx_audio.h"


class generalplus_gpl951xx_device : public unsp_20_device, public device_mixer_interface
{
public:
	template <typename T>
	generalplus_gpl951xx_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock, T &&screen_tag) :
		generalplus_gpl951xx_device(mconfig, tag, owner, clock)
	{
		m_screen.set_tag(std::forward<T>(screen_tag));
	}

	generalplus_gpl951xx_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock);

	void set_spi_romregion(u8 *region, u32 size) { m_spiregion = region; m_spisize = size; }

	auto spi_out() { return m_spi_out.bind(); }
	auto spi_out_cmd() { return m_spi_out_cmd.bind(); }
	auto spi_reset() { return m_spi_reset.bind(); }

	// the PWRKEY pin; boards that wire it up get power off and power key
	// power on, the others keep running when the game clears SYSPW_ON
	auto pwrkey_in() { return m_pwrkey_in.bind(); }

	// SPI0 in master mode; rx is sampled as each byte goes out on tx
	auto spi0_tx() { return m_spi0_tx.bind(); }
	auto spi0_rx() { return m_spi0_rx.bind(); }

	// the I2C master's SCL and SDA outputs, and the SDA line as the slaves
	// drive it (it reads high, pulled up, when nothing drives it low)
	auto i2c_scl() { return m_i2c_scl_cb.bind(); }
	auto i2c_sda() { return m_i2c_sda_cb.bind(); }
	auto i2c_sda_in() { return m_i2c_sda_in_cb.bind(); }

	// the external interrupt inputs
	template <int N> void ext_w(int state);

	auto i80_cmd_out() { return m_i80_cmd_out.bind(); }
	auto i80_data_out() { return m_i80_data_out.bind(); }

	// the PWM outputs of Timers A-D, as the duty cycle: 0 is always low and
	// ffffh always high
	template <unsigned Timer> auto pwm_out() { return m_pwm_out[Timer].bind(); }

	auto porta_in() { return m_port_in[0].bind(); }
	auto portb_in() { return m_port_in[1].bind(); }
	auto portc_in() { return m_port_in[2].bind(); }
	auto portd_in() { return m_port_in[3].bind(); }
	auto porte_in() { return m_port_in[4].bind(); }
	auto portf_in() { return m_port_in[5].bind(); }

	auto porta_out() { return m_port_out[0].bind(); }
	auto portb_out() { return m_port_out[1].bind(); }
	auto portc_out() { return m_port_out[2].bind(); }
	auto portd_out() { return m_port_out[3].bind(); }
	auto porte_out() { return m_port_out[4].bind(); }
	auto portf_out() { return m_port_out[5].bind(); }

	auto adc0_in() { return m_adc_in[0].bind(); }
	auto adc1_in() { return m_adc_in[1].bind(); }
	auto adc2_in() { return m_adc_in[2].bind(); }
	auto adc3_in() { return m_adc_in[3].bind(); }
	auto adc4_in() { return m_adc_in[4].bind(); }
	auto adc5_in() { return m_adc_in[5].bind(); }

	// the reading of the internal LDOV50 channel, the V50 supply (normally the
	// battery) through a quarter divider, 0x5555 for 4.0V
	auto ldov50_in() { return m_ldov50_in.bind(); }

	// the load a finger puts on each capacitive touch pad (by CTS channel),
	// from 0 for none to 255 for a pad that counts 10% more
	auto cts_in() { return m_cts_in.bind(); }

	// the microphone input, read by each conversion of the MIC ADC as a signed
	// 16-bit sample
	auto mic_in() { return m_mic_in.bind(); }

	void recieve_spi_fifo_data(u8 data);

	IRQ_CALLBACK_MEMBER(irq_vector_cb);
	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect);
	void vblank(int state);

protected:
	generalplus_gpl951xx_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock, address_map_constructor internal);

	virtual void device_add_mconfig(machine_config &config) override ATTR_COLD;
	virtual const tiny_rom_entry *device_rom_region() const override ATTR_COLD;
	virtual space_config_vector memory_space_config() const override;

	void gpspi_direct_internal_map(address_map &map) ATTR_COLD;
	template<int Port> void add_port(address_map &map, u32 base) ATTR_COLD;

	virtual void device_start() override ATTR_COLD;
	virtual void device_reset() override ATTR_COLD;

private:
	// SPIFC interface
	u16 spifc_ctrl_r();
	void spifc_ctrl_w(u16 data);
	u16 spifc_cmd_r();
	void spifc_cmd_w(u16 data);
	u16 spifc_para_r();
	void spifc_para_w(u16 data);
	u16 spifc_addrl_r();
	void spifc_addrl_w(u16 data);
	u16 spifc_addrh_r();
	void spifc_addrh_w(u16 data);
	u16 spifc_txdat_r();
	void spifc_txdat_w(u16 data);
	u16 spifc_rxdat_r();
	void spifc_rxdat_w(u16 data);
	u16 spifc_tx_bc_r();
	void spifc_tx_bc_w(u16 data);
	u16 spifc_rx_bc_r();
	void spifc_rx_bc_w(u16 data);
	u16 spifc_timing_r();
	void spifc_timing_w(u16 data);
	u16 spifc_ctrl2_r();
	void spifc_ctrl2_w(u16 data);

	u16 spi_improve_r();
	void spi_improve_w(u16 data);

	u16 pm_ctrl_r();
	void pm_ctrl_w(u16 data);

	u16 tft_status_r();
	void tft_ctrl_w(u16 data);
	void tft_memmode_wcmd_w(u16 data);
	void tft_transfer_frame();
	void tft_transfer_single();

	u16 pllsel_r();
	void pllsel_w(u16 data);

	// Byte swap etc.
	u16 byte_swap_r();
	void byte_swap_w(u16 data);

	// Timers (different compared to GPL162xx)
	template<int Timer> u16 timer_preload_r();
	template<int Timer> void timer_preload_w(u16 data);
	double timer_source_hz(u16 ctrl) const;
	attotime timer_period(int timer, u16 ctrl);
	template<int Timer> u16 timer_ctrl_r();
	template<int Timer> void timer_ctrl_w(u16 data);
	template<int Timer> u16 timer_ccpb_ctrl_r();
	template<int Timer> void timer_ccpb_ctrl_w(u16 data);
	template<int Timer> u16 timer_ccpb_r();
	template<int Timer> void timer_ccpb_w(u16 data);
	void update_pwm(int timer);
	template<int Timer> u16 timer_upcount_r();

	u16 i2c_ctrl_r();
	void i2c_ctrl_w(u16 data);
	u16 i2c_status_r();
	void i2c_status_w(u16 data);
	void i2c_misc_w(u16 data);
	void i2c_scl_out(int state);
	void i2c_sda_out(int state);
	int i2c_sda_r();
	void i2c_send_start();
	void i2c_send_stop();
	int i2c_send_byte(u8 data);
	u8 i2c_receive_byte(bool ack);

	void dac_0_w(uint16_t data);
	void dac_1_w(uint16_t data);

	template<int Port> u16 io_data_r();
	template<int Port> void io_data_w(u16 data);
	template<int Port> u16 io_buffer_r();
	template<int Port> void io_buffer_w(u16 data);
	template<int Port> u16 io_dir_r();
	template<int Port> void io_dir_w(u16 data);
	template<int Port> u16 io_attrib_r();
	template<int Port> void io_attrib_w(u16 data);
	template<int Port> u16 io_drv_r();
	template<int Port> void io_drv_w(u16 data);
	template<int Port> u16 io_mux_r();
	template<int Port> void io_mux_w(u16 data);
	template<int Port> u16 io_latch_r();

	u16 key_change_enable1_r();
	void key_change_enable1_w(u16 data);
	u16 key_change_enable2_r();
	void key_change_enable2_w(u16 data);
	u16 key_change_status1_r();
	void key_change_status1_w(u16 data);
	u16 key_change_status2_r();
	void key_change_status2_w(u16 data);
	void sample_key_change();
	u16 key_change_status1();
	u16 key_change_status2();

	void halt_w(u16 data);
	bool halt_wake_pending();
	void halt_wake_check();

	template<int Port> void io_latch_w(u16 data);
	template<int Port> u16 io_keyen_r();
	template<int Port> void io_keyen_w(u16 data);

	u16 spi_bank_r();
	void spi_bank_w(u16 data);

	u16 spi_direct_r(offs_t offset);
	u16 spi_direct_bank_r(offs_t offset);

	u16 flash_r(offs_t offset);
	void flash_map(address_map &map) ATTR_COLD;

	u8 get_byte_from_rx_fifo();

	u16 pwrkey_state_r();
	u16 sys_ctrl_r();
	void sys_ctrl_w(u16 data);
	TIMER_CALLBACK_MEMBER(pwrkey_poll);

	void clock_ctrl_w(u16 data);
	u16 clk_ctrl0_r();
	void clk_ctrl0_w(u16 data);

	u16 power_state_r();
	void watchdog_ctrl_w(u16 data);

	u16 pllclkwait_r();
	void pllclkwait_w(u16 data);

	u16 cache_ctrl_r();
	void cache_ctrl_w(u16 data);

	void int_status1_w(u16 data);
	void int_status2_w(u16 data);
	void int_status3_w(u16 data);
	u16 int_status1_r();
	u16 int_status2_r();
	u16 int_status3_r();
	void int_priority_1_w(u16 data);
	void int_priority_2_w(u16 data);
	void int_priority_3_w(u16 data);
	u16 int_priority_1_r();
	u16 int_priority_2_r();
	u16 int_priority_3_r();

	void mint_ctrl_w(u16 data);

	void update_interrupts(int state);

	void audioirq_w(int state);
	void videoirq_w(int state);

	u16 madc_ctrl_r();
	void madc_ctrl_w(u16 data);
	u16 madc_data_r();

	u16 micadc_r(offs_t offset);
	void micadc_w(offs_t offset, u16 data);
	void micadc_convert();

	u16 cts_ctrl1_r();
	void cts_ctrl1_w(u16 data);
	u16 cts_status_r();
	void cts_status_w(u16 data);
	u16 cts_cnt_r();
	bool cts_irq_pending() const;

	void spi0_reset_fifos();
	u16 spi0_ctrl_r();
	void spi0_ctrl_w(u16 data);
	u16 spi0_txstatus_r();
	void spi0_txstatus_w(u16 data);
	void spi0_txdata_w(u16 data);
	u16 spi0_rxstatus_r();
	void spi0_rxstatus_w(u16 data);
	u16 spi0_rxdata_r();
	u16 spi0_misc_r();
	void spi0_misc_w(u16 data);

	u16 tft_rgb_ctrl_r();
	void tft_rgb_ctrl_w(u16 data);

	void tft_v_width_w(u16 data);
	void tft_vsync_setup_w(u16 data);
	void tft_v_start_w(u16 data);
	void tft_v_end_w(u16 data);
	void tft_h_width_w(u16 data);
	void tft_hsync_setup_w(u16 data);
	void tft_h_start_w(u16 data);
	void tft_h_end_w(u16 data);
	void tft_v_show_start_w(u16 data);
	void tft_v_show_end_w(u16 data);
	void tft_h_show_start_w(u16 data);
	void tft_h_show_end_w(u16 data);
	void free_height_w(u16 data);
	void free_width_w(u16 data);

	inline u16 read_space(offs_t offset);
	u16 flat_space_r(offs_t offset);
	inline void write_space(offs_t offset, u16 data);

	template<int Timer> TIMER_DEVICE_CALLBACK_MEMBER(timer_cb);

	TIMER_DEVICE_CALLBACK_MEMBER(adc_timer_cb);
	TIMER_DEVICE_CALLBACK_MEMBER(cts_timer_cb);
	TIMER_DEVICE_CALLBACK_MEMBER(tft_transfer_cb);

	u16 m_byteswap;

	u16 m_timer_preload[8];
	u16 m_timer_ctrl[8];
	u16 m_timer_ccpb_ctrl[6];
	u16 m_timer_ccpb[4];

	u16 m_spifc_ctrl;
	u16 m_spifc_ctrl2;
	u32 m_spifc_addr;
	u16 m_spifc_cmd;
	u16 m_spifc_para;
	u16 m_spifc_rx_bc;
	u16 m_spifc_tx_bc;
	u16 m_spifc_timing;
	u8 m_bytes_in_spifc_rx_fifo;
	u8 m_spifc_rx_fifo[16 * 2];
	u16 m_spifc_rx_read_latch;

	u16 m_io_buffer[6];
	u16 m_io_dir[6];
	u16 m_io_attrib[6];
	u16 m_io_keyen[6];
	u16 m_keych_last[6];
	u16 m_keych_ref[6];
	u16 m_keych_enable1;
	u16 m_keych_enable2;
	u16 m_keych_status1;
	u16 m_keych_status2;

	u16 m_sys_ctrl;
	u16 m_pm_ctrl;
	bool m_powered_off;
	bool m_halted;
	emu_timer *m_pwrkey_timer;
	u16 m_clock_ctrl;
	u16 m_cache_ctrl;

	u16 m_int_priority_1;
	u16 m_int_priority_2;
	u16 m_int_priority_3;

	u16 m_misc_int_ctrl;

	u16 m_pllchange;

	u16 m_spi_bank;

	u16 m_memmode_wcmd;
	u16 m_tft_ctrl;
	u16 m_tft_hsync_setup;
	u16 m_tft_h_start;
	bool m_tft_frame_pushed;
	bool m_tft_single_mode;
	bitmap_rgb32 m_tft_bitmap;

	u16 m_tft_rgb_ctrl;

	u16 m_madc_ctrl;
	u16 m_madc_data;

	u16 m_micadc_regs[16];
	u16 m_micadc_fifo[8];
	u8 m_micadc_fifo_head;
	u8 m_micadc_fifo_count;
	u16 m_micadc_data;

	u16 m_cts_ctrl1;
	u16 m_cts_ch;
	u16 m_cts_div;
	u16 m_cts_cycle;
	u16 m_cts_ctrl2;
	u16 m_cts_status;
	u16 m_cts_ctrl3;
	u16 m_cts_cnt;

	u16 m_i2c_ctrl;
	u16 m_i2c_status;
	u16 m_i2c_address;
	u16 m_i2c_data;
	u16 m_i2c_debounce;
	u16 m_i2c_clk;
	u16 m_i2c_misc;
	int m_i2c_scl;
	int m_i2c_sda;

	u8 m_ext_in;
	u16 m_ext_irq;

	u16 m_spi0_ctrl;
	u16 m_spi0_txstatus;
	u16 m_spi0_rxstatus;
	u16 m_spi0_misc;
	u8 m_spi0_rx_fifo[8];
	u8 m_spi0_rx_head;
	u8 m_spi0_rx_count;

	// config
	u8 *m_spiregion;
	u32 m_spisize;

	address_space_config m_flash_config;

	devcb_write8 m_spi_out;
	devcb_write8 m_spi_out_cmd;
	devcb_write8 m_spi_reset;
	devcb_read_line m_pwrkey_in;

	devcb_write16 m_i80_cmd_out;
	devcb_write16 m_i80_data_out;

	devcb_read16::array<6> m_port_in;
	devcb_write16::array<6> m_port_out;

	devcb_write16::array<4> m_pwm_out;

	devcb_read16::array<6> m_adc_in;
	devcb_read16 m_ldov50_in;
	devcb_read8 m_cts_in;
	devcb_read16 m_mic_in;

	devcb_write8 m_spi0_tx;
	devcb_read8 m_spi0_rx;

	devcb_write_line m_i2c_scl_cb;
	devcb_write_line m_i2c_sda_cb;
	devcb_read_line m_i2c_sda_in_cb;

	// devices
	required_device_array<timer_device, 8> m_timer;
	required_device<timer_device> m_adc_timer;
	required_device<timer_device> m_cts_timer;
	required_device<timer_device> m_tft_timer;
	required_device<gpl951xx_rtc_device> m_rtc;
	required_device<gpl_chx_device> m_gpl_chx;
	required_device<dac_16bit_r2r_twos_complement_device> m_dac0;
	required_device<dac_16bit_r2r_twos_complement_device> m_dac1;
	required_device<gpl_dma_device> m_gpl_dma;
	required_device<gpl_timebase_device> m_gpl_timebase;
	required_device<screen_device> m_screen;
	required_device<gcm394_video_device> m_spg_video;
	required_device<sunplus_gcm394_audio_device> m_spg_audio;
	required_shared_ptr<u16> m_mainram;
};

DECLARE_DEVICE_TYPE(GPL951XX, generalplus_gpl951xx_device)

#endif // MAME_MACHINE_GENERALPLUS_GPL951XX_SOC_H
