// license:BSD-3-Clause
// copyright-holders:David Haywood

// known SoCs
//
// GPL95100UA
// GPL95101UA (101 model again has fewer features)
//
// 'B' models have different timer e/f behavior amongst other changes
// GPL95100UB / GPL95100UB1 (unclear what difference is between UB and UB1)
// GPL95101UB / GPL95101UB1 (101 models have fewer features than 100)
//


#include "emu.h"
#include "generalplus_gpl951xx_soc.h"

#include <algorithm>
#include <iterator>

#define LOG_SPIFC     (1U << 1)
#define LOG_TFT       (1U << 2)
#define LOG_OTHER     (1U << 3)
#define LOG_ADC       (1U << 4)
#define LOG_SPI0      (1U << 5)
#define LOG_I2C       (1U << 6)

#define VERBOSE     (LOG_SPIFC | LOG_OTHER)

#include "logmacro.h"


// SPIFC - the directly mapped SPI interface
// provides 'hardware accelerated' SPI features (composing and sending packets to the SPI device)
// including XIP (eXecute In Place) support for flat view of SPI ROM

void generalplus_gpl951xx_device::recieve_spi_fifo_data(u8 data)
{
	if (m_bytes_in_spifc_rx_fifo < (16 * 2))
	{
		m_spifc_rx_fifo[m_bytes_in_spifc_rx_fifo] = data;
		m_bytes_in_spifc_rx_fifo++;
	}
}

u8 generalplus_gpl951xx_device::get_byte_from_rx_fifo()
{
	u8 ret = m_spifc_rx_fifo[0];
	if (m_bytes_in_spifc_rx_fifo > 0)
	{

		for (int i = 1; i < (16 * 2); i++)
		{
			m_spifc_rx_fifo[i - 1] = m_spifc_rx_fifo[i];
		}
		m_spifc_rx_fifo[(16 * 2) - 1] = 0;
		m_bytes_in_spifc_rx_fifo--;
	}
	return ret;
}

// this provides hardware accelerated SPI support, handling much of the underlying SPI
// access, allowing 'easier' use of the device, as well as allowing it to run in XIP
// mode (eXecute In Place) so the CPU can see it as a flat space

// P_SPIFC_Ctrl1

// 15  tx_done
// 14  rx_empty
// 13  idle
// 12
//
// 11
// 10
// 9   ig_clk
// 8   manual
//
// 7   cmio[1]
// 6   cmio[0]
// 5   amio[1]
// 4   amio[0]
//
// 3   mio[1]
// 2   mio[0]
// 1   clk_prestate
// 0   pending

u16 generalplus_gpl951xx_device::spifc_ctrl_r()
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_ctrl_r\n", machine().describe_context());
	u16 ret = m_spifc_ctrl;

	ret |= 0x8000; // tx_done
	if (m_bytes_in_spifc_rx_fifo == 0) ret |= 0x4000; // rx_empty
	ret |= 0x2000; // idle
	ret |= 0x0001; // pending

	return ret;
}

void generalplus_gpl951xx_device::spifc_ctrl_w(u16 data)
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_ctrl_w %04x\n", machine().describe_context(), data);
	m_spifc_ctrl = data;
}

// P_SPIFC_CMD
//
// 15
// 14
// 13  one_cmd
// 12
//
// 11
// 10
//  9  cmd_only
//  8  wo_cmd
//
//  7  wpif_cmd[7]
//  6  wpif_cmd[6]
//  5  wpif_cmd[5]
//  4  wpif_cmd[4]
//
//  3  wpif_cmd[3]
//  2  wpif_cmd[2]
//  1  wpif_cmd[1]
//  0  wpif_cmd[0]

u16 generalplus_gpl951xx_device::spifc_cmd_r()
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_cmd_r\n", machine().describe_context());
	return m_spifc_cmd;
}

void generalplus_gpl951xx_device::spifc_cmd_w(u16 data)
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_cmd_w %02x %02x with param %04x\n", machine().describe_context(), (data & 0xff00) >> 8, data & 0xff, m_spifc_para);

	m_spifc_cmd = data;

	m_spi_reset(1);
	m_spi_out_cmd(data & 0x00ff);

	// With the wo_addr bit set the software supplies no address, but a Page
	// Program still needs one, so the SPIFC sends the address it tracks
	// internally, which advances with every byte programmed. The save code
	// relies on this, seeding the address once and then programming its
	// records with byte-wise wo_addr transactions.
	if (!(m_spifc_para & 0x1000) || (data & 0xff) == 0x02)
	{
		if (m_spifc_ctrl2 & 0xff00) // extended address range, see P_SPIFC_Ctrl2
			m_spi_out((m_spifc_addr >> 24) & 0xff);
		m_spi_out((m_spifc_addr >> 16) & 0xff);
		m_spi_out((m_spifc_addr >> 8) & 0xff);
		m_spi_out((m_spifc_addr >> 0) & 0xff);
	}

	// how does byte count work? the FIFO is apparently in words
	for (int i = 0; i < m_spifc_rx_bc; i++)
	{
		// clock it this many times to push data into the fifo?
		m_spi_out(0x00);
	}

}

// P_SPIFC_PARA
//
// 15
// 14  wo_enha
// 13  to_addr
// 12  wo_addr
//
// 11  dummy_ck_cnt[3]
// 10  dummy_ck_cnt[2]
// 9   dummy_ck_cnt[1]
// 8   dummy_ck_cnt[0]
//
// 7   enhan_by[7]
// 6   enhan_by[6]
// 5   enhan_by[5]
// 4   enhan_by[4]
//
// 3   enhan_by[3]
// 2   enhan_by[2]
// 1   enhan_by[1]
// 0   enhan_by[0]


u16 generalplus_gpl951xx_device::spifc_para_r()
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_para_r\n", machine().describe_context());
	return m_spifc_para;
}

void generalplus_gpl951xx_device::spifc_para_w(u16 data)
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_para_w %04x\n", machine().describe_context(), data);
	m_spifc_para = data;
}

// P_SPIFC_ADDRL
// 15-0 low 16 bits of SPIF Address

u16 generalplus_gpl951xx_device::spifc_addrl_r()
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_addrl_r\n", machine().describe_context());
	return m_spifc_addr & 0x0000ffff;
}

void generalplus_gpl951xx_device::spifc_addrl_w(u16 data)
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_addrl_w %04x\n", machine().describe_context(), data);
	m_spifc_addr = (m_spifc_addr & 0xffff0000) | data;
}

// P_SPIFC_ADDRH
// 15-0  high 16 bits of SPIF Address

u16 generalplus_gpl951xx_device::spifc_addrh_r()
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_addrh_r\n", machine().describe_context());
	return (m_spifc_addr & 0xffff0000) >> 16;
}

void generalplus_gpl951xx_device::spifc_addrh_w(u16 data)
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_addrh_w %04x\n", machine().describe_context(), data);
	m_spifc_addr = (m_spifc_addr & 0x0000ffff) | (data << 16);
}

u16 generalplus_gpl951xx_device::spifc_txdat_r()
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_txdat_r\n", machine().describe_context());
	return 0xffff;
}

void generalplus_gpl951xx_device::spifc_txdat_w(u16 data)
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_txdat_w %04x\n", machine().describe_context(), data);
	m_spi_out(data & 0xff);

	if ((m_spifc_cmd & 0xff) == 0x02)
		m_spifc_addr++; // the internal address follows the bytes programmed
}

// P_SPIFC_RX_Data
//
// 15-0  2 bytes of RX_Data
//
// write the register once before reading the register once

u16 generalplus_gpl951xx_device::spifc_rxdat_r()
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_rxdat_r\n", machine().describe_context());

	/*
	for bfpacman

	after auto command bite spifc_cmd_w is set to 9f (ident)

	at 672 R1 will be xx00 (results from device)
	R2 will be xxxx (results from device)

	continuing to 232 it restores these values and it checks if R1 is 0000 (it shouldn't be)

	at 237 it gets a value of C814 from 0d69 (RAM) and puts it in R1
	at 239 is compares R1 with R2
	*/

	return m_spifc_rx_read_latch;
}


void generalplus_gpl951xx_device::spifc_rxdat_w(u16 data)
{
	// write here to latch a word from the fifo into the read register
	u16 word = get_byte_from_rx_fifo();
	word = (get_byte_from_rx_fifo() << 8) | word;

	m_spifc_rx_read_latch = word;
}


// P_SPIFC_TX_BC - SPIFC TX byte count register
//
// 15-9 unused
// 8-0  9-bit byte count (TX_BC)

u16 generalplus_gpl951xx_device::spifc_tx_bc_r()
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_tx_bc_r\n", machine().describe_context());
	return m_spifc_tx_bc;
}

void generalplus_gpl951xx_device::spifc_tx_bc_w(u16 data)
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_tx_bc_w %04x\n", machine().describe_context(), data);
	m_spifc_tx_bc = data;
}

// P_SPIFC_RX_BC - SPIFC RX byte count register
//
// 15-9 unused
// 8-0  9-bit byte count (RX_BC)

u16 generalplus_gpl951xx_device::spifc_rx_bc_r()
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_rx_bc_r\n", machine().describe_context());
	return m_spifc_rx_bc;
}

void generalplus_gpl951xx_device::spifc_rx_bc_w(u16 data)
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_rx_bc_w %04x\n", machine().describe_context(), data);
	m_spifc_rx_bc = data;
}

u16 generalplus_gpl951xx_device::spifc_timing_r()
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_timing_r\n", machine().describe_context());
	return m_spifc_timing;
}

void generalplus_gpl951xx_device::spifc_timing_w(u16 data)
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_timing_w %04x\n", machine().describe_context(), data);
	m_spifc_timing = data;
}

// P_SPIFC_Ctrl2
//
// 15-8  Ear[7:0] - Extend address range from 24 bits to 32-bits
// 7-1
// 0     en - SPF flash controller enable
//
// With Ear set the SPIFC sends 4-byte addresses, for the 4-byte address
// commands of flash parts larger than 128Mbit. The pokgoget boot code sets
// it to FFh for a part that reports 256Mbit or more in its RDID capacity
// byte, and its flash code picks the 4-byte address commands (13h, 21h,
// ECh...) over their 3-byte address forms whenever it's set.

u16 generalplus_gpl951xx_device::spifc_ctrl2_r()
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_ctrl2_r\n", machine().describe_context());
	return m_spifc_ctrl2;
}

void generalplus_gpl951xx_device::spifc_ctrl2_w(u16 data)
{
	LOGMASKED(LOG_SPIFC, "%s: spifc_ctrl2_w %04x\n", machine().describe_context(), data);
	m_spifc_ctrl2 = data;
}

u16 generalplus_gpl951xx_device::spi_improve_r()
{
	LOGMASKED(LOG_SPIFC, "%s: spi_improve_r\n", machine().describe_context());
	return 0x0000;
}

void generalplus_gpl951xx_device::spi_improve_w(u16 data)
{
	LOGMASKED(LOG_SPIFC, "%s: spi_improve_w %04x\n", machine().describe_context(), data);
}

// Other bits

// P_PM_Ctrl - power on hold time, LVR level, over temperature and LDO
// voltages; none of these have any effect here
u16 generalplus_gpl951xx_device::pm_ctrl_r()
{
	LOGMASKED(LOG_OTHER, "%s: pm_ctrl_r\n", machine().describe_context());
	return m_pm_ctrl;
}

void generalplus_gpl951xx_device::pm_ctrl_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: pm_ctrl_w %04x\n", machine().describe_context(), data);
	m_pm_ctrl = data;
}

u16 generalplus_gpl951xx_device::pllsel_r()
{
	logerror("%s: pllsel_r\n", machine().describe_context());
	return m_pllchange;
}

void generalplus_gpl951xx_device::pllsel_w(u16 data)
{
	// very similar to pllchange on GPL162xx, but with extra SPI bits
	logerror("%s: generalplus_gpl951xx_device::pllsel_w %04x\n", machine().describe_context(), data);
	m_pllchange = data;
}

u16 generalplus_gpl951xx_device::byte_swap_r()
{
	return m_byteswap;
}

void generalplus_gpl951xx_device::byte_swap_w(u16 data)
{
	// words read from ROM are written here during the checksum routine in RAM, and must
	// be shifted for the checksum to pass.
	m_byteswap = ((data & 0xff00) >> 8) | ((data & 0x00ff) << 8);
}

void generalplus_gpl951xx_device::device_start()
{
	unsp_20_device::device_start();

	m_tft_bitmap.allocate(320, 240);

	m_pwrkey_timer = timer_alloc(FUNC(generalplus_gpl951xx_device::pwrkey_poll), this);

	// the I2C lines idle high, the external interrupt inputs low
	m_i2c_scl = 1;
	m_i2c_sda = 1;
	m_ext_in = 0;

	save_item(NAME(m_byteswap));
	save_item(NAME(m_timer_ctrl));
	save_item(NAME(m_timer_preload));
	save_item(NAME(m_timer_ccpb_ctrl));
	save_item(NAME(m_timer_ccpb));
	save_item(NAME(m_spifc_ctrl));
	save_item(NAME(m_spifc_ctrl2));
	save_item(NAME(m_spifc_addr));
	save_item(NAME(m_spifc_cmd));
	save_item(NAME(m_spifc_para));
	save_item(NAME(m_spifc_rx_bc));
	save_item(NAME(m_spifc_tx_bc));
	save_item(NAME(m_spifc_timing));
	save_item(NAME(m_bytes_in_spifc_rx_fifo));
	save_item(NAME(m_spi_bank));
	save_item(NAME(m_memmode_wcmd));
	save_item(NAME(m_tft_ctrl));
	save_item(NAME(m_tft_hsync_setup));
	save_item(NAME(m_tft_h_start));
	save_item(NAME(m_tft_frame_pushed));
	save_item(NAME(m_tft_single_mode));
	save_item(NAME(m_spifc_rx_fifo));
	save_item(NAME(m_spifc_rx_read_latch));
	save_item(NAME(m_io_buffer));
	save_item(NAME(m_io_dir));
	save_item(NAME(m_io_attrib));
	save_item(NAME(m_io_keyen));
	save_item(NAME(m_keych_last));
	save_item(NAME(m_keych_ref));
	save_item(NAME(m_keych_enable1));
	save_item(NAME(m_keych_enable2));
	save_item(NAME(m_keych_status1));
	save_item(NAME(m_keych_status2));
	save_item(NAME(m_sys_ctrl));
	save_item(NAME(m_pm_ctrl));
	save_item(NAME(m_powered_off));
	save_item(NAME(m_halted));
	save_item(NAME(m_clock_ctrl));
	save_item(NAME(m_cache_ctrl));
	save_item(NAME(m_int_priority_1));
	save_item(NAME(m_int_priority_2));
	save_item(NAME(m_int_priority_3));
	save_item(NAME(m_misc_int_ctrl));
	save_item(NAME(m_pllchange));
	save_item(NAME(m_tft_rgb_ctrl));
	save_item(NAME(m_madc_ctrl));
	save_item(NAME(m_madc_data));
	save_item(NAME(m_micadc_regs));
	save_item(NAME(m_micadc_fifo));
	save_item(NAME(m_micadc_fifo_head));
	save_item(NAME(m_micadc_fifo_count));
	save_item(NAME(m_micadc_data));
	save_item(NAME(m_cts_ctrl1));
	save_item(NAME(m_cts_ch));
	save_item(NAME(m_cts_div));
	save_item(NAME(m_cts_cycle));
	save_item(NAME(m_cts_ctrl2));
	save_item(NAME(m_cts_status));
	save_item(NAME(m_cts_ctrl3));
	save_item(NAME(m_cts_cnt));
	save_item(NAME(m_i2c_ctrl));
	save_item(NAME(m_i2c_status));
	save_item(NAME(m_i2c_address));
	save_item(NAME(m_i2c_data));
	save_item(NAME(m_i2c_debounce));
	save_item(NAME(m_i2c_clk));
	save_item(NAME(m_i2c_misc));
	save_item(NAME(m_i2c_scl));
	save_item(NAME(m_i2c_sda));
	save_item(NAME(m_ext_in));
	save_item(NAME(m_ext_irq));
	save_item(NAME(m_spi0_ctrl));
	save_item(NAME(m_spi0_txstatus));
	save_item(NAME(m_spi0_rxstatus));
	save_item(NAME(m_spi0_misc));
	save_item(NAME(m_spi0_rx_fifo));
	save_item(NAME(m_spi0_rx_head));
	save_item(NAME(m_spi0_rx_count));

	//set_vectorbase(0x8ff8); // uses vectors in the SPI space for IRQs
	set_bootvectorbase(0x8ff8); // uses vector in internal ROM for boot
}

void generalplus_gpl951xx_device::device_reset()
{
	unsp_20_device::device_reset();
	m_spg_video->set_disallow_resolution_control();
	m_spg_video->reset();

	m_byteswap = 0;

	for (int i = 0; i < 8; i++)
	{
		m_timer_ctrl[i] = 0;
		m_timer_preload[i] = 0;
	}
	std::fill(std::begin(m_timer_ccpb_ctrl), std::end(m_timer_ccpb_ctrl), 0);
	std::fill(std::begin(m_timer_ccpb), std::end(m_timer_ccpb), 0);
	for (int i = 0; i < 4; i++)
		update_pwm(i);

	m_spifc_ctrl = 0;
	m_spifc_ctrl2 = 0;
	m_spifc_addr = 0;
	m_spifc_cmd = 0;
	m_spifc_para = 0;
	m_spifc_rx_bc = 0;
	m_spifc_tx_bc = 0;
	m_spifc_timing = 0;
	m_bytes_in_spifc_rx_fifo = 0;
	m_spifc_rx_read_latch = 0;

	// centre the CHA/CHB DACs; a converter that never gets fed must rest at
	// mid-scale, not at the bottom rail where it eats all the mixing headroom
	m_dac0->write(0);
	m_dac1->write(0);
	m_memmode_wcmd = 0;
	m_tft_ctrl = 0;
	m_tft_hsync_setup = 0;
	m_tft_h_start = 0;
	m_tft_frame_pushed = false;
	m_tft_single_mode = false;
	m_keych_enable1 = 0;
	m_keych_enable2 = 0;
	m_keych_status1 = 0;
	m_keych_status2 = 0;
	m_spi_bank = 0;
	m_sys_ctrl = 0;
	m_pm_ctrl = 0;
	m_powered_off = false;
	m_halted = false;
	m_pwrkey_timer->adjust(attotime::never);
	m_clock_ctrl = 0;
	m_cache_ctrl = 0;
	m_int_priority_1 = 0;
	m_int_priority_2 = 0;
	m_int_priority_3 = 0;
	m_misc_int_ctrl = 0;
	m_pllchange = 0;
	m_tft_rgb_ctrl = 0;

	m_adc_timer->adjust(attotime::never);
	m_madc_ctrl = 0;
	m_madc_data = 0;

	std::fill(std::begin(m_micadc_regs), std::end(m_micadc_regs), 0);
	std::fill(std::begin(m_micadc_fifo), std::end(m_micadc_fifo), 0);
	m_micadc_fifo_head = 0;
	m_micadc_fifo_count = 0;
	m_micadc_data = 0;

	m_cts_timer->adjust(attotime::never);
	m_cts_ctrl1 = 0;
	m_cts_ch = 0;
	m_cts_div = 0;
	m_cts_cycle = 0;
	m_cts_ctrl2 = 0;
	m_cts_status = 0;
	m_cts_ctrl3 = 0;
	m_cts_cnt = 0;

	m_i2c_ctrl = 0;
	m_i2c_status = 0;
	m_i2c_address = 0;
	m_i2c_data = 0;
	m_i2c_debounce = 0;
	m_i2c_clk = 0;
	m_i2c_misc = 0;
	i2c_scl_out(1);
	i2c_sda_out(1);

	m_ext_irq = 0;

	m_spi0_ctrl = 0;
	m_spi0_txstatus = 0;
	m_spi0_rxstatus = 0;
	m_spi0_misc = 0;
	spi0_reset_fifos();

	for (int i = 0; i < 6; i++)
	{
		m_io_buffer[i] = 0;
		m_io_dir[i] = 0;
		m_io_attrib[i] = 0;
		m_io_keyen[i] = 0;
		m_keych_last[i] = 0;
		m_keych_ref[i] = 0;
	}

	for (int i = 0; i < 16 * 2; i++)
		m_spifc_rx_fifo[i] = 0;
}

// Timers

void generalplus_gpl951xx_device::dac_0_w(uint16_t data)
{
	m_dac0->write(data);
}

void generalplus_gpl951xx_device::dac_1_w(uint16_t data)
{
	m_dac1->write(data);
}

// Other timers are more generic
// although timers e and f have different behavior depending on SoC

template<int Timer>
u16 generalplus_gpl951xx_device::timer_ctrl_r()
{
	logerror("%s: timer%c_ctrl_r\n", machine().describe_context(), 'a'+Timer);
	return m_timer_ctrl[Timer];
}

template<int Timer>
void generalplus_gpl951xx_device::timer_ctrl_w(u16 data)
{
	char const *const SRCB_NAME[8] =
	{
		"2048Hz",
		"1024Hz",
		"256Hz",
		"TimeBaseB",
		"TimeBaseA",
		"(logic low)",
		"(logic high)",
		"EXT1 with pre-scaler"
	};

	char const *const SRCA_NAME[16] =
	{
		"SYSCLK/2",
		"SYSCLK/256",
		"32768Hz",
		"8192Hz",
		"4096Hz",
		"(logic high)",
		"Timer Overflow",
		"EXT0 with pre-scaler",
		"(logic low)",
		"9: reserved",
		"a: reserved",
		"b: reserved",
		"c: reserved",
		"d: reserved",
		"e: reserved",
		"f: reserved"
	};

	u8 tmxif_clear = (data & 0x8000) >> 15;
	u8 tmxie = (data & 0x4000) >> 14;
	u8 tmxen = (data & 0x2000) >> 13;
	u8 ext0sel = (data & 0x0c00) >> 10;
	u8 ext1sel = (data & 0x0300) >> 8;
	u8 srcbsel = (data & 0x0070) >> 4;
	u8 srcasel = (data & 0x000f) >> 0;

	logerror("%s: timer%c_ctrl_w %04x (tmxif_clear %01x) (interrupt enabled %01x) (timer enabled %01x) (ext0sel %01x) (ext1sel %01x) (srcbsel %01x) (srcasel %01x)\n",
			machine().describe_context(), 'a'+Timer, data,
			tmxif_clear, tmxie, tmxen, ext0sel, ext1sel, SRCB_NAME[srcbsel], SRCA_NAME[srcasel]);

	if (data & 0x8000)
	{
		m_timer_ctrl[Timer] &= 0x7fff;
	}

	if ((data & 0x2000) != (m_timer_ctrl[Timer] & 0x2000))
	{
		if (data & 0x2000)
		{
			const attotime period = timer_period(Timer, data);
			if (!period.is_never())
				m_timer[Timer]->adjust(attotime::zero, 0, period);
			else
				m_timer[Timer]->adjust(attotime::never);
		}
		else
		{
			m_timer[Timer]->adjust(attotime::never);
		}

	}

	m_timer_ctrl[Timer] = (m_timer_ctrl[Timer] & 0x8000) | (data & 0x7fff);
	update_pwm(Timer);
	update_interrupts(1);
}

// The count is clocked by source A and source B together. Only one of them
// is taken to clock it: source A, unless it's held high, when source B does
// (tamasmrt's firmware updater times its card reads this way, at 256Hz).
// 0 is returned for the time bases, the other logic levels, overflow
// chaining and the external sources, which aren't emulated.
// (SYSCLK is twice the unSP clock, so SYSCLK/2 is simply clock())
double generalplus_gpl951xx_device::timer_source_hz(u16 ctrl) const
{
	switch (ctrl & 0x000f)
	{
	case 0x0: return clock();         // SYSCLK/2
	case 0x1: return clock() / 128.0; // SYSCLK/256
	case 0x2: return 32768.0;
	case 0x3: return 8192.0;
	case 0x4: return 4096.0;
	case 0x5: // logic high
		switch ((ctrl & 0x0070) >> 4)
		{
		case 0x0: return 2048.0;
		case 0x1: return 1024.0;
		case 0x2: return 256.0;
		default: return 0.0;
		}
	default: return 0.0;
	}
}

attotime generalplus_gpl951xx_device::timer_period(int timer, u16 ctrl)
{
	// the timer counts up from the preload value and overflows after
	// (0x10000 - preload) counts of the selected source A
	const u32 counts = 0x10000 - m_timer_preload[timer];
	const double srcfreq = timer_source_hz(ctrl);

	if (srcfreq != 0.0)
		return attotime::from_hz(srcfreq / counts);

	return attotime::never;
}

template<int Timer>
u16 generalplus_gpl951xx_device::timer_preload_r()
{
	logerror("%s: timer%c_preload_r\n", machine().describe_context(), 'a'+Timer);
	return m_timer_preload[Timer];
}

template<int Timer>
void generalplus_gpl951xx_device::timer_preload_w(u16 data)
{
	logerror("%s: timer%c_preload_w %04x\n", machine().describe_context(), 'a'+Timer, data);
	m_timer_preload[Timer] = data;

	// bftetris enables its sample timers before writing the preload, so the
	// period has to follow preload changes made while the timer is running
	if (m_timer_ctrl[Timer] & 0x2000)
	{
		const attotime period = timer_period(Timer, m_timer_ctrl[Timer]);
		if (!period.is_never())
			m_timer[Timer]->adjust(period, 0, period);
		else
			m_timer[Timer]->adjust(attotime::never);
	}
	update_pwm(Timer);
}



// P_Timerx_CCPB_Ctrl
//
// 15  CCPBxEN[1]  - 00 = CCPB Mode Disabled, 01 = Capture Enabled, 10 = Comparison Enabled, 11 = PWM/BAM Enabled
// 14  CCPBxEN[0]
// 13
// 12
//
// 11
// 10
//  9  CAPxSEL[1]  - 00 = every falling, 01 = every rising, 10/11 = reserved
//  8  CAPxSEL[0]
//
//  7
//  6
//  5  CMPxSEL[1] - 00 = high pulse on CCPB, 01 = low pulse on CCPB, 10 = unaffected on CCPB, 11 = reserved
//  4  CMPxSEL[0]
//
//  3
//  2
//  1  PWMxSEL[1] - 00 = PWM mode/NRO output, 01 = PWM mode/NRZ output, 10 = BAM mode/NRO output, 11 = BAM mode/NRZ output
//  0  PWMxSEL[0]

template<int Timer>
u16 generalplus_gpl951xx_device::timer_ccpb_ctrl_r()
{
	return m_timer_ccpb_ctrl[Timer];
}

template<int Timer>
void generalplus_gpl951xx_device::timer_ccpb_ctrl_w(u16 data)
{
	logerror("%s: timer%c_ccpb_ctrl_w %04x\n", machine().describe_context(), 'a'+Timer, data);
	m_timer_ccpb_ctrl[Timer] = data;
	update_pwm(Timer);
}

template<int Timer>
u16 generalplus_gpl951xx_device::timer_ccpb_r()
{
	return m_timer_ccpb[Timer];
}

template<int Timer>
void generalplus_gpl951xx_device::timer_ccpb_w(u16 data)
{
	logerror("%s: timer%c_ccpb_w %04x\n", machine().describe_context(), 'a'+Timer, data);
	m_timer_ccpb[Timer] = data;
	update_pwm(Timer);
}

// In PWM mode the CCPB pin is high from the preload up to the compare value
// and low for the rest of the count. segapet2 has ten evenly spaced backlight
// levels like that: with a preload of 4480h, a compare value of 447Fh is off
// and FFFFh is full on. BAM mode is taken for PWM, and Timers E and F, which
// share their compare registers, are left out.
void generalplus_gpl951xx_device::update_pwm(int timer)
{
	if (timer >= 4)
		return;

	u32 duty = 0;
	if (BIT(m_timer_ctrl[timer], 13) && BIT(m_timer_ccpb_ctrl[timer], 14, 2) == 3)
	{
		const u32 counts = 0x10000 - m_timer_preload[timer];
		const u32 high = std::max<s32>(m_timer_ccpb[timer] + 1 - m_timer_preload[timer], 0);
		duty = u64(high) * 0xffff / counts;
	}
	m_pwm_out[timer](duty);
}

// The count runs up from the preload at the source A rate and goes back to
// the preload as it overflows. tamasmrt times out its card transfers on
// Timer A's count, so it has to move at the right rate: a count that jumped
// about would end a transfer at random.
template<int Timer>
u16 generalplus_gpl951xx_device::timer_upcount_r()
{
	const u16 ctrl = m_timer_ctrl[Timer];
	const double srcfreq = timer_source_hz(ctrl);
	if (!BIT(ctrl, 13) || srcfreq == 0.0)
		return m_timer_preload[Timer];

	const u32 counts = 0x10000 - m_timer_preload[Timer];
	const u64 ticks = u64(m_timer[Timer]->elapsed().as_double() * srcfreq);
	return m_timer_preload[Timer] + (ticks % counts);
}



// I2C - a master like the Samsung S3C24xx IIC. I2C_Ctrl holds the
// acknowledge enable in bit 7 and the transfer pending flag in bit 4.
// I2C_Status holds the mode in bits 7-6 (2 for master receive, 3 for master
// transmit), the busy flag in bit 5 (writing 1 sends a start and the
// address in I2C_Data, writing 0 a stop), the output enable in bit 4 and
// the acknowledge bit received last in bit 0 (1 when none came). After the
// address and after each byte the pending flag is set; I2C_Data then holds
// the byte received, or takes the next one to send. Unlike on the S3C24xx,
// writing 1 to the pending flag clears it and lets the next byte go:
// tamasmrt resumes each transfer by writing I2C_Ctrl back as it reads it.
// A byte takes no time, and tamasmrt polls the pending flag, so the
// interrupt is not emulated; neither is slave mode. Clearing bit 0 of
// I2C_MISC resets the controller.
u16 generalplus_gpl951xx_device::i2c_ctrl_r()
{
	return m_i2c_ctrl;
}

void generalplus_gpl951xx_device::i2c_ctrl_w(u16 data)
{
	LOGMASKED(LOG_I2C, "%s: i2c_ctrl_w %04x\n", machine().describe_context(), data);

	const bool resume = BIT(data, 4) && BIT(m_i2c_ctrl, 4);
	m_i2c_ctrl = data & ~0x0010;
	if (!resume || !BIT(m_i2c_status, 5))
		return;

	switch (BIT(m_i2c_status, 6, 2))
	{
	case 2:
		m_i2c_data = i2c_receive_byte(BIT(m_i2c_ctrl, 7));
		break;

	case 3:
		m_i2c_status = (m_i2c_status & ~0x0001) | i2c_send_byte(m_i2c_data);
		break;
	}
	m_i2c_ctrl |= 0x0010;
}

u16 generalplus_gpl951xx_device::i2c_status_r()
{
	return m_i2c_status;
}

void generalplus_gpl951xx_device::i2c_status_w(u16 data)
{
	LOGMASKED(LOG_I2C, "%s: i2c_status_w %04x\n", machine().describe_context(), data);

	const bool busy = BIT(m_i2c_status, 5);
	const u8 mode = BIT(data, 6, 2);
	m_i2c_status = (m_i2c_status & 0x000f) | (data & 0x00d0);

	if (BIT(data, 5) && BIT(data, 4) && (mode >= 2))
	{
		// start, or repeated start, and the address
		i2c_send_start();
		const u8 address = (mode == 2) ? (m_i2c_data | 0x01) : (m_i2c_data & 0xfe);
		m_i2c_status = (m_i2c_status & ~0x0001) | i2c_send_byte(address) | 0x0020;
		m_i2c_ctrl |= 0x0010;
	}
	else if (!BIT(data, 5) && busy)
	{
		i2c_send_stop();
	}
	else
	{
		m_i2c_status |= busy ? 0x0020 : 0x0000;
	}
}

void generalplus_gpl951xx_device::i2c_misc_w(u16 data)
{
	LOGMASKED(LOG_I2C, "%s: i2c_misc_w %04x\n", machine().describe_context(), data);

	if (BIT(m_i2c_misc, 0) && !BIT(data, 0))
	{
		// let go of the bus
		i2c_scl_out(1);
		i2c_sda_out(1);
		m_i2c_status &= ~0x0021;
		m_i2c_ctrl &= ~0x0010;
	}
	m_i2c_misc = data;
}

void generalplus_gpl951xx_device::i2c_scl_out(int state)
{
	if (m_i2c_scl != state)
	{
		m_i2c_scl = state;
		m_i2c_scl_cb(state);
	}
}

void generalplus_gpl951xx_device::i2c_sda_out(int state)
{
	if (m_i2c_sda != state)
	{
		m_i2c_sda = state;
		m_i2c_sda_cb(state);
	}
}

int generalplus_gpl951xx_device::i2c_sda_r()
{
	return m_i2c_sda & m_i2c_sda_in_cb();
}

void generalplus_gpl951xx_device::i2c_send_start()
{
	i2c_sda_out(1);
	i2c_scl_out(1);
	i2c_sda_out(0);
	i2c_scl_out(0);
}

void generalplus_gpl951xx_device::i2c_send_stop()
{
	i2c_sda_out(0);
	i2c_scl_out(1);
	i2c_sda_out(1);
}

int generalplus_gpl951xx_device::i2c_send_byte(u8 data)
{
	for (int i = 7; i >= 0; i--)
	{
		i2c_sda_out(BIT(data, i));
		i2c_scl_out(1);
		i2c_scl_out(0);
	}

	i2c_sda_out(1);
	i2c_scl_out(1);
	const int nack = i2c_sda_r();
	i2c_scl_out(0);

	LOGMASKED(LOG_I2C, "i2c sent %02x, %s\n", data, nack ? "no acknowledge" : "acknowledged");
	return nack;
}

u8 generalplus_gpl951xx_device::i2c_receive_byte(bool ack)
{
	u8 data = 0;
	i2c_sda_out(1);
	for (int i = 0; i < 8; i++)
	{
		i2c_scl_out(1);
		data = (data << 1) | i2c_sda_r();
		i2c_scl_out(0);
	}

	i2c_sda_out(ack ? 0 : 1);
	i2c_scl_out(1);
	i2c_scl_out(0);
	i2c_sda_out(1);

	LOGMASKED(LOG_I2C, "i2c received %02x\n", data);
	return data;
}

// TFT

// 15
// 14
// 13
// 12
//
// 11
// 10
//  9
//  8
//
//  7  MEM_STATE[3] or HSTS[1] - horizontal status register
//  6  MEM_STATE[2] or HSTS[0]
//  5  MEM_STATE[1] or VSTS[1] - vertical status register
//  4  MEM_STATE[0] or VSTS[0]
//
//  3
//  2
//  1  Frame Interrupt Occured
//  0

u16 generalplus_gpl951xx_device::tft_status_r()
{
	LOGMASKED(LOG_TFT, "%s: tft_status_r\n", machine().describe_context());

	// GeneralPlus' I80 driver waits for the memory mode state to be idle (0)
	// before each access; 4 is a write strobe
	const bool sending = m_tft_single_mode && !m_tft_timer->remaining().is_never();
	return sending ? 0x0040 : 0x0000;
}

// 15  VSU
// 14  INLA
// 13  BEN
// 12  HCMP
//
// 11  DINV
// 10  CINV
//  9  HINV
//  8  VINV
//
//  7  MODE[3]
//  6  MODE[2]
//  5  MODE[1]
//  4  MODE[0]
//
//  3  CLK_SEL[2]
//  2  CLK_SEL[1]
//  1  CLK_SEL[0]
//  0  TFTEN

void generalplus_gpl951xx_device::tft_ctrl_w(u16 data)
{
	u8 vsu   = (data & 0x8000) >> 15;
	u8 inla  = (data & 0x4000) >> 14;
	u8 ben   = (data & 0x2000) >> 13;
	u8 hcmp  = (data & 0x1000) >> 12;
	u8 dinv  = (data & 0x0800) >> 11;
	u8 cinv  = (data & 0x0400) >> 10;
	u8 hinv  = (data & 0x0200) >> 9;
	u8 vinv  = (data & 0x0100) >> 8;
	u8 mode  = (data & 0x00f0) >> 4;
	u8 clk_s = (data & 0x000e) >> 1;
	u8 tften = (data & 0x0001) >> 0;

	static char const *const modenames[16] =
	{
		"0: UPS051 mode",
		"1: UPS052 mode",
		"2: CCIR656 mode",
		"3: PARALLEL mode",
		"4: TOCN mode",
		"5: reserved",
		"6: reserved",
		"7: reserved",
		"8: I80 CMD write",
		"9: I80 CMD read",
		"a: I80 DATA write",
		"b: I80 DATA read",
		"c: I80 Continuous mode",
		"d: I80 Single mode",
		"e: reserved",
		"f: reserved"
	};

	LOGMASKED(LOG_TFT, "%s: tft_ctrl_w %04x (vsa %1x inla %1x ben %1x hcmp %1x dinv %1x cinv %1x hinv %1x vinv %1x mode (%s) clck_s %1x tft_en %1x\n", machine().describe_context(), data,
		vsu, inla, ben, hcmp, dinv, cinv, hinv, vinv, modenames[mode], clk_s, tften);

	m_tft_ctrl = data;

	if (tften)
	{
		if (mode == 0x8)
			m_i80_cmd_out(m_memmode_wcmd);
		else if (mode == 0x0a)
			m_i80_data_out(m_memmode_wcmd);
		else if (mode == 0x0d) // I80 Single mode - the TFT engine pushes one PPU frame to the panel
			tft_transfer_single();
		else if (mode == 0x0c) // I80 Continuous mode pushes a frame every vblank, see vblank()
			m_tft_single_mode = false;
	}
	else
	{
		m_tft_single_mode = false;
	}
}

// In single mode the frame interrupt belongs to the frame the game asked
// for: the PPU renders it while the TFT engine streams it to the panel and
// signals the end of the frame when the transfer completes. punirune builds
// its sprite list in the main loop and copies it to the PPU from that
// interrupt, which only works out if the interrupt follows the push rather
// than coming from free running video timing. The frame end stays flagged
// until the game acknowledges it: pokebala sometimes takes over 500us to get
// to it, and waits for it forever if it goes away.
void generalplus_gpl951xx_device::tft_transfer_single()
{
	const rectangle visarea = m_screen->visible_area();
	const u32 writes = visarea.width() * visarea.height() * (BIT(m_tft_ctrl, 13) ? 2 : 1);

	tft_transfer_frame();
	m_tft_single_mode = true;

	// The TFT clock is SYSCLK divided by CLK_SEL + 1, and each write strobe is
	// low for HSync_Setup + 1 of its clocks, then high for H_Start + 1.
	// segapet2 paces its main loop by these transfers: 50 system clocks per
	// byte, or 59 frames per second.
	const u32 cycle = (m_tft_hsync_setup + 1) + (m_tft_h_start + 1);
	const u32 divider = BIT(m_tft_ctrl, 1, 3) + 1;
	m_tft_timer->adjust(attotime::from_ticks(writes * cycle * divider, clock() * 2));
}

TIMER_DEVICE_CALLBACK_MEMBER(generalplus_gpl951xx_device::tft_transfer_cb)
{
	m_spg_video->vblank(1);
}

u32 generalplus_gpl951xx_device::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	if (m_powered_off)
	{
		bitmap.fill(rgb_t::black(), cliprect);
		return 0;
	}

	// when the game pushes frames to the panel over the i80 bus using the TFT
	// memory modes, the panel shows the most recently pushed frame - the game
	// only pushes when it has finished composing a frame, sampling the live
	// PPU state instead shows partially rebuilt scenes (background flicker in
	// punirune's mini-games)
	if (m_tft_frame_pushed)
	{
		if (!(m_tft_ctrl & 0x0001)) // display off
		{
			bitmap.fill(rgb_t::black(), cliprect);
			return 0;
		}
		copybitmap(bitmap, m_tft_bitmap, 0, 0, 0, 0, cliprect);
		return 0;
	}

	// no output while the PPU is disabled (punirune turns the PPU off while it
	// rebuilds the scene when waking from sleep, the partial state must not show)
	if (!m_spg_video->ppu_enabled())
	{
		bitmap.fill(rgb_t::black(), cliprect);
		return 0;
	}
	return m_spg_video->screen_update(screen, bitmap, cliprect);
}

// stream a full PPU-rendered frame out of the I80 interface as RGB565 byte pairs
// (used by games that let the TFT engine transfer the PPU output to the panel
//  in memory mode instead of showing the PPU output on an RGB panel directly)
void generalplus_gpl951xx_device::tft_transfer_frame()
{
	const rectangle visarea = m_screen->visible_area();

	m_tft_frame_pushed = true;

	if (m_spg_video->ppu_enabled())
		m_spg_video->screen_update(*m_screen, m_tft_bitmap, visarea);
	else
		m_tft_bitmap.fill(rgb_t::black(), visarea);

	for (int y = visarea.min_y; y <= visarea.max_y; y++)
	{
		u32 const *const src = &m_tft_bitmap.pix(y);
		for (int x = visarea.min_x; x <= visarea.max_x; x++)
		{
			u32 const pix = src[x];
			u16 const rgb565 = ((pix & 0xf80000) >> 8) | ((pix & 0x00fc00) >> 5) | ((pix & 0x0000f8) >> 3);
			m_i80_data_out(rgb565 >> 8);
			m_i80_data_out(rgb565 & 0xff);
		}
	}
}

void generalplus_gpl951xx_device::vblank(int state)
{
	if (state)
		sample_key_change();

	// the vblank signal comes from the TFT controller's timing generator, if the
	// TFT is disabled there is no video timing, so no new frame interrupts occur
	// (bubltea disables the TFT and PPU while idle and doesn't acknowledge the
	//  video IRQ in that state, so would otherwise be flooded with interrupts)
	if (state && !(m_tft_ctrl & 0x0001))
		return;

	if (state && ((m_tft_ctrl & 0x00f1) == 0x00c1)) // I80 Continuous mode
		tft_transfer_frame();

	// in single mode the frame interrupts come from the pushed frames
	if (m_tft_single_mode)
		return;

	m_spg_video->vblank(state);
}

void generalplus_gpl951xx_device::tft_memmode_wcmd_w(u16 data)
{
	LOGMASKED(LOG_TFT, "%s: tft_memmode_wcmd_w %04x\n", machine().describe_context(), data);
	m_memmode_wcmd = data;
}


u16 generalplus_gpl951xx_device::tft_rgb_ctrl_r()
{
	LOGMASKED(LOG_TFT, "%s: tft_rgb_ctrl_r\n", machine().describe_context());
	return m_tft_rgb_ctrl;
}

void generalplus_gpl951xx_device::tft_rgb_ctrl_w(u16 data)
{
	LOGMASKED(LOG_TFT, "%s: tft_rgb_ctrl_w %04x\n", machine().describe_context(), data);
	m_tft_rgb_ctrl = data;
}

void generalplus_gpl951xx_device::tft_v_width_w(u16 data)
{
	LOGMASKED(LOG_TFT, "%s: tft_v_width_w %04x\n", machine().describe_context(), data);
}

void generalplus_gpl951xx_device::tft_vsync_setup_w(u16 data)
{
	LOGMASKED(LOG_TFT, "%s: tft_vsync_setup_w %04x\n", machine().describe_context(), data);
}

void generalplus_gpl951xx_device::tft_v_start_w(u16 data)
{
	LOGMASKED(LOG_TFT, "%s: tft_v_start_w %04x\n", machine().describe_context(), data);
}

void generalplus_gpl951xx_device::tft_v_end_w(u16 data)
{
	LOGMASKED(LOG_TFT, "%s: tft_v_end_w %04x\n", machine().describe_context(), data);
}

void generalplus_gpl951xx_device::tft_h_width_w(u16 data)
{
	LOGMASKED(LOG_TFT, "%s: tft_h_width_w %04x\n", machine().describe_context(), data);
}

void generalplus_gpl951xx_device::tft_hsync_setup_w(u16 data)
{
	LOGMASKED(LOG_TFT, "%s: tft_hsync_setup_w %04x\n", machine().describe_context(), data);
	m_tft_hsync_setup = data & 0x01ff;
}

void generalplus_gpl951xx_device::tft_h_start_w(u16 data)
{
	LOGMASKED(LOG_TFT, "%s: tft_h_start_w %04x\n", machine().describe_context(), data);
	m_tft_h_start = data & 0x1fff;
}

void generalplus_gpl951xx_device::tft_h_end_w(u16 data)
{
	LOGMASKED(LOG_TFT, "%s: tft_h_end_w %04x\n", machine().describe_context(), data);
}

void generalplus_gpl951xx_device::tft_v_show_start_w(u16 data)
{
	LOGMASKED(LOG_TFT, "%s: tft_v_show_start_w %04x\n", machine().describe_context(), data);
}

void generalplus_gpl951xx_device::tft_v_show_end_w(u16 data)
{
	LOGMASKED(LOG_TFT, "%s: tft_v_show_end_w %04x\n", machine().describe_context(), data);
}

void generalplus_gpl951xx_device::tft_h_show_start_w(u16 data)
{
	LOGMASKED(LOG_TFT, "%s: tft_h_show_start_w %04x\n", machine().describe_context(), data);
}

void generalplus_gpl951xx_device::tft_h_show_end_w(u16 data)
{
	LOGMASKED(LOG_TFT, "%s: tft_h_show_end_w %04x\n", machine().describe_context(), data);
}

// the PPU frame size for panels other than QVGA, only noticeable in sprite
// centre coordinates, as the other layers draw from the top left corner
void generalplus_gpl951xx_device::free_height_w(u16 data)
{
	LOGMASKED(LOG_TFT, "%s: free_height_w %04x\n", machine().describe_context(), data);
	m_spg_video->set_free_height(data);
}

void generalplus_gpl951xx_device::free_width_w(u16 data)
{
	LOGMASKED(LOG_TFT, "%s: free_width_w %04x\n", machine().describe_context(), data);
	m_spg_video->set_free_width(data);
}

//

u16 generalplus_gpl951xx_device::spi_bank_r()
{
	LOGMASKED(LOG_SPIFC, "%s: spi_bank_r\n", machine().describe_context());
	return m_spi_bank;
}

void generalplus_gpl951xx_device::spi_bank_w(u16 data)
{
	LOGMASKED(LOG_SPIFC, "%s: spi_bank_w %04x\n", machine().describe_context(), data);
	m_spi_bank = data;
}

template<int Timer>
TIMER_DEVICE_CALLBACK_MEMBER(generalplus_gpl951xx_device::timer_cb)
{
	m_timer_ctrl[Timer] |= 0x8000;
	if (Timer == 5 && BIT(m_micadc_regs[0], 7))
		micadc_convert();
	update_interrupts(1);

	if (Timer == 6)
		m_gpl_chx->process_cha_fifo(); // is cha hardwired to timerg overflow?
	else if (Timer == 7)
		m_gpl_chx->process_chb_fifo(); // is cha hardwired to timerh overflow?
}


TIMER_DEVICE_CALLBACK_MEMBER( generalplus_gpl951xx_device::adc_timer_cb )
{
	m_madc_ctrl |= 0x8000;
	m_madc_ctrl |= 0x0080; // apparently always set after the first ADC operation, no way to clear?
}


// P_MADC_Ctrl
//
// 15  ADCRIF/C  - ADC Ready Interrupt Flag/Clear
// 14  ADCRIEN   - ADC Interrupt Enable
// 13
// 12
//
// 11
// 10
//  9
//  8
//
//  7  CNVRDY    - Conversion Ready
//  6  STRCNV    - Manual Start Conversion
//  5  MIASE     - ADC Conversion Error Flag 1
//  4  ASIME     - ADC Conversion Error Flag 2
//
//  3  CHSEL     - ADC Channel Selection (manual mode)
//  2
//  1
//  0

u16 generalplus_gpl951xx_device::madc_ctrl_r()
{
	LOGMASKED(LOG_ADC, "%s: madc_ctrl_r\n", machine().describe_context());
	return m_madc_ctrl;
}

void generalplus_gpl951xx_device::madc_ctrl_w(u16 data)
{
	char const *const CHANNEL_NAME[8] =
	{
		"LINEIN 0",
		"LINEIN 1",
		"LINEIN 2",
		"LINEIN 3",
		"LINEIN 4",
		"LINEIN 5",
		"1.2V bandgap",
		"LDOV50"
	};

	LOGMASKED(LOG_ADC, "%s: madc_ctrl_w %04x\n", machine().describe_context(), data);

	if (data & 0x8000)
	{
		// clear IRQ flag
		data = data &~ 0x8000;
	}

	if (data & 0x0010)
	{
		// clear Error Flag 2
		data = data &~ 0x0010;
	}

	if (data & 0x0020)
	{
		// clear Error Flag 1
		data = data &~ 0x0020;
	}

	if (data & 0x0040) // Manual start
	{
		data = data & ~0x0040;
		data = data & ~0x0080;

		u8 channel = data & 0x0007;

		LOGMASKED(LOG_ADC, "manual ADC conversion on port %s\n", CHANNEL_NAME[channel]);

		// The internal channels are read against a 3.0V full scale: tamasmrt
		// takes LDOV50 * 12 / 65536 as its battery voltage, and its boot check
		// wants LDOV50 / 4 to be at least 2.625 / 16 of the bandgap reading,
		// so it powers off below 3.15V. Both agree with V50 through a quarter
		// divider on a 3.0V scale.
		if (channel < 6)
			m_madc_data = m_adc_in[channel]();
		else if (channel == 6)
			m_madc_data = 0x6666; // 1.2V bandgap
		else
			m_madc_data = m_ldov50_in();

		m_adc_timer->adjust(attotime::from_usec(10));
	}

	m_madc_ctrl = data;
}

u16 generalplus_gpl951xx_device::madc_data_r()
{
	LOGMASKED(LOG_ADC, "%s: madc_data_r\n", machine().describe_context());
	return m_madc_data;
}


// MIC ADC - the microphone's converter, with an 8 sample FIFO. Timer F's
// overflow starts each conversion: tamasmrt runs Timer F at 8kHz, with its
// interrupt off, to listen through the FIFO, and at 48kHz on the FIQ to
// read one sample a tick.
//
// 79b0  MICADC_Setup   bit 7 enables the conversions (tamasmrt sets it to
//                      start listening and clears it to stop)
// 79b1  MICGAIN_Ctrl
// 79b3  ASMICADC_Ctrl  bit 15 is the FIFO full flag (write 1 to clear),
//                      bit 14 enables its interrupt, on IRQ1
// 79b4  ASMICDAC_Data  the oldest sample in the FIFO, signed
// 79b5  MICAGC_UpThres
// 79b7  MICADC_SH_WAIT
// 79b8  MICADC_DataMAX
// 79b9  MICADC_DataMIN
// 79ba  MICADC_FLAG
// 79bb  MICADC_GAIN
// 79bc  MICAGC_Ctrl
// 79bd  MICAGC_Time
// 79be  MICAGC_Enable
// 79bf  MICAGC_Status
//
// tamasmrt reads the FIFO eight times to flush it before it listens, so
// starting and stopping the conversions leaves the FIFO as it is. The other
// registers are only stored: the microphone is taken as it comes, without
// the gain or the AGC.

u16 generalplus_gpl951xx_device::micadc_r(offs_t offset)
{
	if (offset == 0x4)
	{
		// reading an empty FIFO repeats the last sample
		if (!m_micadc_fifo_count)
			return m_micadc_data;

		const u16 data = m_micadc_fifo[m_micadc_fifo_head];
		if (!machine().side_effects_disabled())
		{
			m_micadc_data = data;
			m_micadc_fifo_head = (m_micadc_fifo_head + 1) & 7;
			m_micadc_fifo_count--;
		}
		return data;
	}

	return m_micadc_regs[offset];
}

void generalplus_gpl951xx_device::micadc_w(offs_t offset, u16 data)
{
	LOGMASKED(LOG_ADC, "%s: micadc_w %04x %04x\n", machine().describe_context(), 0x79b0 + offset, data);

	switch (offset)
	{
	case 0x3:
		m_micadc_regs[offset] = (m_micadc_regs[offset] & ~data & 0x8000) | (data & 0x7fff);
		update_interrupts(1);
		break;

	case 0x4:
		break;

	default:
		m_micadc_regs[offset] = data;
		break;
	}
}

void generalplus_gpl951xx_device::micadc_convert()
{
	// a sample that finds the FIFO full is lost
	if (m_micadc_fifo_count == 8)
		return;

	m_micadc_fifo[(m_micadc_fifo_head + m_micadc_fifo_count) & 7] = m_mic_in();
	if (++m_micadc_fifo_count == 8)
		m_micadc_regs[0x3] |= 0x8000;
}


// CTS - capacitive touch sensing. The counter counts a reference clock for
// CTS_CYCLE oscillations of the pad selected by CTS_CH, so a finger on the
// pad, which slows its oscillator, raises the count. Only what tamasmrt uses
// is known, from its use of GeneralPlus' touch key library: it sets
// CTS_Ctrl1 to 048e, then starts each measurement by setting bits 15 and 0,
// takes the end of the measurement as an interrupt flagged in bit 7 of
// INT_Status2, clears it by writing back CTS_Status, then reads CTS_CNT. It
// sets both nibbles of CTS_CH to the pad number. Bit 7 of CTS_Ctrl1 is taken
// to be the interrupt enable and bit 0 of CTS_Status the end flag. The
// oscillator and the counter clock rates are guesses: the library calibrates
// the untouched counts away, a finger has to raise them by about 7 over its
// 52 cycles, and it averages sums of 40 counts in 16 bits, so they have to
// stay below about 800.
u16 generalplus_gpl951xx_device::cts_ctrl1_r()
{
	return m_cts_ctrl1;
}

void generalplus_gpl951xx_device::cts_ctrl1_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: cts_ctrl1_w %04x\n", machine().describe_context(), data);

	m_cts_ctrl1 = data & ~0x8000;

	if (!BIT(data, 0))
		m_cts_timer->adjust(attotime::never);
	else if (BIT(data, 15))
		m_cts_timer->adjust(attotime::from_usec(std::max<u16>(m_cts_cycle, 1)));
}

TIMER_DEVICE_CALLBACK_MEMBER(generalplus_gpl951xx_device::cts_timer_cb)
{
	// 10 counts per cycle untouched, up to 10% more with the most load
	const u32 load = m_cts_in(m_cts_ch & 0x000f);
	m_cts_cnt = (u32(m_cts_cycle) * (2560 + load)) >> 8;

	m_cts_status |= 0x0001;
	update_interrupts(1);
}

u16 generalplus_gpl951xx_device::cts_status_r()
{
	return m_cts_status;
}

void generalplus_gpl951xx_device::cts_status_w(u16 data)
{
	m_cts_status &= ~data;
	update_interrupts(1);
}

u16 generalplus_gpl951xx_device::cts_cnt_r()
{
	return m_cts_cnt;
}

bool generalplus_gpl951xx_device::cts_irq_pending() const
{
	return BIT(m_cts_status, 0) && BIT(m_cts_ctrl1, 7);
}


// SPI0 - general purpose SPI port with 8 byte FIFOs (SPI1 at 7920 has the
// same registers and is not emulated). Only master mode is emulated: a byte
// written to TXData goes out at once and the byte clocked in at the same time
// lands in the RX FIFO, so the TX FIFO always reads empty and the port is
// never busy. The interrupts are not emulated.

void generalplus_gpl951xx_device::spi0_reset_fifos()
{
	m_spi0_rx_head = 0;
	m_spi0_rx_count = 0;
	m_spi0_rxstatus &= ~0x0100; // RX_BUF_OVER_ERROR
}

// P_SPI0_Ctrl - 15 enable, 13 loopback, 11 reset, 8 slave mode,
// 5 clock phase, 4 clock polarity, 2-0 SCK as SYSCLK/2 to SYSCLK/128
u16 generalplus_gpl951xx_device::spi0_ctrl_r()
{
	return m_spi0_ctrl;
}

void generalplus_gpl951xx_device::spi0_ctrl_w(u16 data)
{
	LOGMASKED(LOG_SPI0, "%s: spi0_ctrl_w %04x\n", machine().describe_context(), data);

	if (BIT(data, 11))
		spi0_reset_fifos();

	if (BIT(data, 15) && (data & 0x2100))
		logerror("%s: SPI0 loopback and slave modes are not emulated (%04x)\n", machine().describe_context(), data);

	m_spi0_ctrl = data;
}

// P_SPI0_TXStatus - 15 TX interrupt flag (write 1 to clear), 14 TX interrupt
// enable, 6-4 TX interrupt level, 2-0 TX_Flag, taken to be the TX FIFO fill
u16 generalplus_gpl951xx_device::spi0_txstatus_r()
{
	return m_spi0_txstatus;
}

void generalplus_gpl951xx_device::spi0_txstatus_w(u16 data)
{
	LOGMASKED(LOG_SPI0, "%s: spi0_txstatus_w %04x\n", machine().describe_context(), data);

	if (BIT(data, 14))
		logerror("%s: SPI0 TX interrupt is not emulated\n", machine().describe_context());

	m_spi0_txstatus = data & 0x4070;
}

void generalplus_gpl951xx_device::spi0_txdata_w(u16 data)
{
	LOGMASKED(LOG_SPI0, "%s: spi0_txdata_w %02x\n", machine().describe_context(), data & 0xff);

	// nothing is shifted while disabled, held in reset or in slave mode
	if (!BIT(m_spi0_ctrl, 15) || BIT(m_spi0_ctrl, 11) || BIT(m_spi0_ctrl, 8))
		return;

	const u8 rx = m_spi0_rx();
	m_spi0_tx(data & 0xff);

	if (m_spi0_rx_count < std::size(m_spi0_rx_fifo))
	{
		m_spi0_rx_fifo[(m_spi0_rx_head + m_spi0_rx_count) % std::size(m_spi0_rx_fifo)] = rx;
		m_spi0_rx_count++;
	}
	else
	{
		m_spi0_rxstatus |= 0x0100; // RX_BUF_OVER_ERROR, the new byte is dropped
	}
}

// P_SPI0_RXStatus - 15 RX interrupt flag (write 1 to clear), 14 RX interrupt
// enable, 9 RX FIFO full, 8 RX overrun, 6-4 RX interrupt level,
// 2-0 RX_Flag, taken to be the RX FIFO fill
u16 generalplus_gpl951xx_device::spi0_rxstatus_r()
{
	const bool full = m_spi0_rx_count == std::size(m_spi0_rx_fifo);
	return m_spi0_rxstatus | (full ? 0x0200 : 0x0000) | (m_spi0_rx_count & 0x0007);
}

void generalplus_gpl951xx_device::spi0_rxstatus_w(u16 data)
{
	LOGMASKED(LOG_SPI0, "%s: spi0_rxstatus_w %04x\n", machine().describe_context(), data);

	if (BIT(data, 14))
		logerror("%s: SPI0 RX interrupt is not emulated\n", machine().describe_context());

	m_spi0_rxstatus = (m_spi0_rxstatus & 0x0100) | (data & 0x4070);
}

u16 generalplus_gpl951xx_device::spi0_rxdata_r()
{
	if (!m_spi0_rx_count)
	{
		LOGMASKED(LOG_SPI0, "%s: spi0_rxdata_r with the RX FIFO empty\n", machine().describe_context());
		return 0x0000;
	}

	const u8 data = m_spi0_rx_fifo[m_spi0_rx_head];
	if (!machine().side_effects_disabled())
	{
		m_spi0_rx_head = (m_spi0_rx_head + 1) % std::size(m_spi0_rx_fifo);
		m_spi0_rx_count--;
	}
	return data;
}

// P_SPI0_Misc - 9 overwrite when the RX FIFO is full, 8 smart FIFO mode,
// 4 busy, 3 RX FIFO full, 2 RX FIFO not empty, 1 TX FIFO not full,
// 0 TX FIFO empty
u16 generalplus_gpl951xx_device::spi0_misc_r()
{
	const bool full = m_spi0_rx_count == std::size(m_spi0_rx_fifo);
	return m_spi0_misc | (full ? 0x0008 : 0x0000) | (m_spi0_rx_count ? 0x0004 : 0x0000) | 0x0003;
}

void generalplus_gpl951xx_device::spi0_misc_w(u16 data)
{
	LOGMASKED(LOG_SPI0, "%s: spi0_misc_w %04x\n", machine().describe_context(), data);

	if (data & 0x0300)
		logerror("%s: SPI0 overwrite and smart FIFO modes are not emulated (%04x)\n", machine().describe_context(), data);

	m_spi0_misc = data & 0x0300;
}


template<int Port>
u16 generalplus_gpl951xx_device::io_data_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::io_%c_data_r\n", machine().describe_context(), 'a' + Port);
	// pins configured as outputs read back the driven level, not the external state
	// (punirune scans its IR finger sensor by alternating IOB6 between output low
	//  and input with pull-up, and relies on the driven phase reading back 0)
	const u16 dir = m_io_dir[Port];
	const u16 pull = ~dir & ~m_io_attrib[Port];
	u16 driven = m_io_buffer[Port] & (dir | pull);
	driven ^= (dir & ~m_io_attrib[Port]);
	return (m_port_in[Port]() & ~dir) | (driven & dir);
}

template<int Port>
void generalplus_gpl951xx_device::io_data_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::io_%c_data_w %04x\n", machine().describe_context(), 'a' + Port, data);
	m_io_buffer[Port] = data;
	m_port_out[Port](data);
}

template<int Port>
u16 generalplus_gpl951xx_device::io_buffer_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::io_%c_buffer_r\n", machine().describe_context(), 'a' + Port);
	return m_io_buffer[Port];
}

template<int Port>
void generalplus_gpl951xx_device::io_buffer_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::io_%c_buffer_w %04x\n", machine().describe_context(), 'a' + Port, data);
	m_io_buffer[Port] = data;
	m_port_out[Port](data);
}

template<int Port>
u16 generalplus_gpl951xx_device::io_dir_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::io_%c_dir_r\n", machine().describe_context(), 'a' + Port);
	return m_io_dir[Port];
}

template<int Port>
void generalplus_gpl951xx_device::io_dir_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::io_%c_dir_w %04x\n", machine().describe_context(), 'a' + Port, data);
	m_io_dir[Port] = data;
}

template<int Port>
u16 generalplus_gpl951xx_device::io_attrib_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::io_%c_attrib_r\n", machine().describe_context(), 'a' + Port);
	return m_io_attrib[Port];
}

template<int Port>
void generalplus_gpl951xx_device::io_attrib_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::io_%c_attrib_w %04x\n", machine().describe_context(), 'a' + Port, data);
	m_io_attrib[Port] = data;
}

template<int Port>
u16 generalplus_gpl951xx_device::io_drv_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::io_%c_drv_r\n", machine().describe_context(), 'a' + Port);
	return 0xffff;
}

template<int Port>
void generalplus_gpl951xx_device::io_drv_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::io_%c_drv_w %04x\n", machine().describe_context(), 'a' + Port, data);
}

template<int Port>
u16 generalplus_gpl951xx_device::io_mux_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::io_%c_mux_r\n", machine().describe_context(), 'a' + Port);
	return 0xffff;
}

template<int Port>
void generalplus_gpl951xx_device::io_mux_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::io_%c_mux_w %04x\n", machine().describe_context(), 'a' + Port, data);
}

template<int Port>
u16 generalplus_gpl951xx_device::io_latch_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::io_%c_latch_r\n", machine().describe_context(), 'a' + Port);
	// reading the latch register captures the reference level the key change
	// detection compares the pins against
	const u16 cur = m_port_in[Port]();
	m_keych_ref[Port] = cur;
	return cur;
}

template<int Port>
void generalplus_gpl951xx_device::io_latch_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::io_%c_latch_w %04x\n", machine().describe_context(), 'a' + Port, data);
}

template<int Port>
u16 generalplus_gpl951xx_device::io_keyen_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::io_%c_keyen_r\n", machine().describe_context(), 'a' + Port);
	return m_io_keyen[Port];
}

template<int Port>
void generalplus_gpl951xx_device::io_keyen_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::io_%c_keyen_w %04x\n", machine().describe_context(), 'a' + Port, data);
	m_io_keyen[Port] = data;
}

// Key change wake sources (not in the GPL951 datasheet header, but used by the
// GPL95101 games; enable/status bit layouts inferred from the values written:
// 78a7/78ab bits 7-0 follow IOA key change enable bits 7-0 (pokeissh arms its
// button, 7867 = 0002 paired with 78a7 = 0002, pokemech 7867 = 0001 with
// 78a7 = 0001), bits 15-8 follow IOB bits 7-0 (punirune arms the d-pad,
// 786f = 001e paired with 78a7 = 1e00), 78aa/78ae follow the IOF key change
// enable directly (788f = 8000 for the button on IOF15, 78aa = 8000).
// The status registers are write-1-to-clear, the games write back the value
// they read to acknowledge.

u16 generalplus_gpl951xx_device::key_change_enable1_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::key_change_enable1_r\n", machine().describe_context());
	return m_keych_enable1;
}

void generalplus_gpl951xx_device::key_change_enable1_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::key_change_enable1_w %04x\n", machine().describe_context(), data);
	m_keych_enable1 = data;
}

u16 generalplus_gpl951xx_device::key_change_enable2_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::key_change_enable2_r\n", machine().describe_context());
	return m_keych_enable2;
}

void generalplus_gpl951xx_device::key_change_enable2_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::key_change_enable2_w %04x\n", machine().describe_context(), data);
	m_keych_enable2 = data;
}

// as long as an enabled pin differs from the reference level the status
// keeps asserting; punirune's sleep loop clears the status and re-reads it
// within microseconds, an edge-only latch would always be lost
u16 generalplus_gpl951xx_device::key_change_status1()
{
	const u16 live_a = (m_port_in[0]() ^ m_keych_ref[0]) & m_io_keyen[0];
	const u16 live_b = (m_port_in[1]() ^ m_keych_ref[1]) & m_io_keyen[1];
	return m_keych_status1 | (live_a & 0x00ff) | ((live_b & 0x00ff) << 8);
}

u16 generalplus_gpl951xx_device::key_change_status2()
{
	const u16 live = (m_port_in[5]() ^ m_keych_ref[5]) & m_io_keyen[5];
	return m_keych_status2 | live;
}

u16 generalplus_gpl951xx_device::key_change_status1_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::key_change_status1_r\n", machine().describe_context());
	return key_change_status1();
}

void generalplus_gpl951xx_device::key_change_status1_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::key_change_status1_w %04x\n", machine().describe_context(), data);
	m_keych_status1 &= ~data;
}

u16 generalplus_gpl951xx_device::key_change_status2_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::key_change_status2_r\n", machine().describe_context());
	return key_change_status2();
}

void generalplus_gpl951xx_device::key_change_status2_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::key_change_status2_w %04x\n", machine().describe_context(), data);
	m_keych_status2 &= ~data;
}

void generalplus_gpl951xx_device::sample_key_change()
{
	// sampled once per frame; enough to catch button presses for the sleep wake
	for (int port = 0; port < 6; port++)
	{
		const u16 cur = m_port_in[port]();
		const u16 diff = (cur ^ m_keych_last[port]) & m_io_keyen[port];
		m_keych_last[port] = cur;

		if (!diff)
			continue;

		// the status registers latch changes on any key change enabled pin, the
		// 78a7/78aa enable registers only gate the wake condition (punirune
		// briefly disarms them while checking for wake events every sleep
		// cycle, presses landing in that window must not be lost)
		if (port == 0) // IOA
			m_keych_status1 |= diff & 0x00ff;
		else if (port == 1) // IOB
			m_keych_status1 |= (diff & 0x00ff) << 8;
		else if (port == 5) // IOF
			m_keych_status2 |= diff;
		// key change behavior on IOC-IOE is unobserved
	}

	halt_wake_check();
}

// Writing 500Ah to HALT stops the system clock until a low power event:
// an enabled RTC interrupt, an external interrupt flag, an armed key change
// or the power key. The parts the system clock runs, like the video, the
// timers and the timebases, don't wake it: pixlstar switches off by halting
// with timebase B still running, and restarts as soon as it wakes. The games
// halt with interrupts off and look at the flags themselves on waking:
// tamasmrt clears a stale accelerometer interrupt flag in standby, halts, and
// only reads the accelerometer if the flag was raised while it was halted.
void generalplus_gpl951xx_device::halt_w(u16 data)
{
	if (data != 0x500a)
	{
		LOGMASKED(LOG_OTHER, "%s: halt_w %04x\n", machine().describe_context(), data);
		return;
	}

	if (!halt_wake_pending())
	{
		m_halted = true;
		suspend(SUSPEND_REASON_HALT, true);
	}
}

bool generalplus_gpl951xx_device::halt_wake_pending()
{
	return m_rtc->irq_pending() ||
			m_ext_irq ||
			(key_change_status1() & m_keych_enable1) || (key_change_status2() & m_keych_enable2) ||
			(!m_pwrkey_in.isunset() && m_pwrkey_in());
}

void generalplus_gpl951xx_device::halt_wake_check()
{
	if (m_halted && halt_wake_pending())
	{
		m_halted = false;
		resume(SUSPEND_REASON_HALT);
	}
}

// Misc

// P_PwrKey_State - bit 0 is high while the power key is pressed
u16 generalplus_gpl951xx_device::pwrkey_state_r()
{
	return m_pwrkey_in() & 1;
}

// While SYSPW_ON is set the system holds its own power on; clearing it
// switches the system off until the power key powers it on again, which
// starts everything but the battery backed RTC from reset. Titles that
// power off when idle rely on this to come back on through the power key.
TIMER_CALLBACK_MEMBER(generalplus_gpl951xx_device::pwrkey_poll)
{
	if (m_pwrkey_in())
	{
		LOGMASKED(LOG_OTHER, "power key pressed, powering on\n");
		reset();
	}
}

u16 generalplus_gpl951xx_device::sys_ctrl_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::sys_ctrl_r\n", machine().describe_context());
	return m_sys_ctrl;
}

void generalplus_gpl951xx_device::sys_ctrl_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::sys_ctrl_w %04x\n", machine().describe_context(), data);
	const bool power_off = BIT(m_sys_ctrl, 15) && !BIT(data, 15);
	m_sys_ctrl = data;

	if (power_off && !m_pwrkey_in.isunset())
	{
		LOGMASKED(LOG_OTHER, "%s: SYSPW_ON cleared, powering off\n", machine().describe_context());
		m_powered_off = true;
		suspend(SUSPEND_REASON_HALT, true);
		m_pwrkey_timer->adjust(attotime::from_msec(10), 0, attotime::from_msec(10));
	}
}

void generalplus_gpl951xx_device::clock_ctrl_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::clock_ctrl_w %04x\n", machine().describe_context(), data);
	m_clock_ctrl = data;
}

u16 generalplus_gpl951xx_device::clk_ctrl0_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::clk_ctrl0_r\n", machine().describe_context());
	return 0x0000;
}

void generalplus_gpl951xx_device::clk_ctrl0_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::clk_ctrl0 %04x\n", machine().describe_context(), data);
}

void generalplus_gpl951xx_device::watchdog_ctrl_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::watchdog_ctrl_w %04x\n", machine().describe_context(), data);
}

u16 generalplus_gpl951xx_device::power_state_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::power_state_r\n", machine().describe_context());
	return 0x0002;
}

u16 generalplus_gpl951xx_device::pllclkwait_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::pllclkwait_r\n", machine().describe_context());
	return 0x0000;
}

void generalplus_gpl951xx_device::pllclkwait_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::pllclkwait_w %04x\n", machine().describe_context(), data);
}

// sets bit 0x0002 then expects it to have cleared
u16 generalplus_gpl951xx_device::cache_ctrl_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::cache_ctrl_r\n", machine().describe_context());
	return m_cache_ctrl & ~ 0x0002;
}

void generalplus_gpl951xx_device::cache_ctrl_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::cache_ctrl_w %04x\n", machine().describe_context(), data);
	m_cache_ctrl = data;
}

// P_INT_Status1
//
// 15  KEYIF  - Key-change interrupt status (R/W)
// 14  ADCRIF - Line ADC Converstion Ready interrupt status
// 13  PwrONIF - Power on key change event status
// 12  OTIF    - Over temperature event status
//
// 11  UARTIF  - UART Interrupt status
// 10  SPI0    - Serial Peripheral Interface 0 interrupt status
//  9  FPIF    - FP Interrupt Status (LCD)
//  8
//
//  7  ASIF    - Line ADC Auto Sample Mode FIFO full interrupt status
//  6
//  5  AUDBIF  - Audio Channel B (CHB) FIFO Empty Interrupt status
//  4  AUDAIF  - Audio Channel A (CHA) FIFO Empty Interrupt status
//
//  3  USB     - USB interrupt status
//  2  DMA     - System DMA interrupt status
//  1  EXT1IF  - External interrupt 1 status (R/W)
//  0  EXT0IF  - External interrupt 0 status (R/W)

u16 generalplus_gpl951xx_device::int_status1_r()
{
	u16 ret = 0x0000;
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::int_status1_r\n", machine().describe_context());

	if (m_gpl_chx->is_cha_fifo_empty_irq())
		ret |= 0x0010;

	if (m_gpl_chx->is_chb_fifo_empty_irq())
		ret |= 0x0020;

	ret |= m_ext_irq;

	return ret;
}

void generalplus_gpl951xx_device::int_status1_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::int_status1_w %04x\n", machine().describe_context(), data);

	// the external interrupt flags clear when written with 1
	m_ext_irq &= ~(data & 0x0003);
	update_interrupts(1);
}

// The external interrupts flag EXT0IF and EXT1IF in INT_Status1 and are
// serviced on IRQ2. Bits 0 and 1 of MINT_Ctrl are taken to enable EXT0 and
// EXT1 and bits 4 and 5 to make them take a rising rather than a falling
// edge: tamasmrt sets 0011h for its accelerometer's active high data ready
// and FIFO watermark output.
template <int N>
void generalplus_gpl951xx_device::ext_w(int state)
{
	state = state ? 1 : 0;
	if (BIT(m_ext_in, N) == state)
		return;
	m_ext_in = (m_ext_in & ~(1 << N)) | (state << N);

	if (BIT(m_misc_int_ctrl, N) && (state == BIT(m_misc_int_ctrl, 4 + N)))
	{
		m_ext_irq |= 1 << N;
		update_interrupts(1);
	}
}

template void generalplus_gpl951xx_device::ext_w<0>(int state);
template void generalplus_gpl951xx_device::ext_w<1>(int state);

// P_INT_Status2
//
// 15
// 14
// 13
// 12
//
// 11  KSIF - Key-Scan Interrupt status
// 10  TMBCIF - TimebaseC interrupt status
//  9  TMBBIF - TimebaseB interrupt status
//  8  TMBAIF - TimebaseA interrupt status
//
//  7  CTSIF  - CTS Controller interrupt status
//  6
//  5  I2C - I2C Controller interrupt status
//  4  NAND - NAND Flash Controller interrupt status
//
//  3
//  2 SPI1    - Serial Peripheral Interface 1 interrupt status
//  1 RTC     - RTC Controller interrupt status
//  0 ADCFF   - MIC ADC Auto Sample Mode FIFO Full interrupt status

u16 generalplus_gpl951xx_device::int_status2_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::int_status2_r\n", machine().describe_context());
	u16 ret = 0;

	if (m_gpl_timebase->timebase_irq_flag<0>())
		ret |= 0x0100;

	if (m_gpl_timebase->timebase_irq_flag<1>())
		ret |= 0x0200;

	if (m_gpl_timebase->timebase_irq_flag<2>())
		ret |= 0x0400;

	if (BIT(m_cts_status, 0))
		ret |= 0x0080;

	if (m_rtc->irq_pending())
		ret |= 0x0002;

	if (BIT(m_micadc_regs[0x3], 15))
		ret |= 0x0001;

	return ret;
}

void generalplus_gpl951xx_device::int_status2_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::int_status2_w %04x\n", machine().describe_context(), data);
	// none of this bits are listed as writeable for GPL95xx or GPL162xx
}

// P_INT_Status3
//
// 15  TMHIF - TimerH Interrupt status
// 14  TMGIF - TimerG Interrupt status
// 13  TMFIF - TimerF Interrupt status
// 12  TMEIF - TimerE Interrupt status
//
// 11  TMDIF - TimerD Interrupt status
// 10  TMCIF - TimerC Interrupt status
//  9  TMBIF - TimerB Interrupt status
//  8  TMAIF - TimerA Interrupt status
//
//  7  UNEXP - unexpected access Interrupt status
//  6
//  5
//  4
//
//  3
//  2 BEAT - SPU beat interrupt status (R/W)
//  1
//  0

u16 generalplus_gpl951xx_device::int_status3_r()
{
	u16 ret = 0;
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::int_status3_r\n", machine().describe_context());

	for (int i = 0; i < 8; i++)
		if (m_timer_ctrl[i] & 0x8000)
			ret |= 0x0100 << i;

	return ret;
}

void generalplus_gpl951xx_device::int_status3_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::int_status3_w %04x\n", machine().describe_context(), data);
	// bit 2 (SPU Beat Interrupt) is listed as R/W for GPL95, but not GPL162? (verify)
}

u16 generalplus_gpl951xx_device::int_priority_1_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::int_priority_1_r\n", machine().describe_context());
	return m_int_priority_1;
}

void generalplus_gpl951xx_device::int_priority_1_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::int_priority_1_w %04x\n", machine().describe_context(), data);
	m_int_priority_1 = data;
}

u16 generalplus_gpl951xx_device::int_priority_2_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::int_priority_2_r\n", machine().describe_context());
	return m_int_priority_2;
}

void generalplus_gpl951xx_device::int_priority_2_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::int_priority_2_w %04x\n", machine().describe_context(), data);
	m_int_priority_2 = data;
}

u16 generalplus_gpl951xx_device::int_priority_3_r()
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::int_priority_3_r\n", machine().describe_context());
	return m_int_priority_3;
}

void generalplus_gpl951xx_device::int_priority_3_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::int_priority_3_w %04x\n", machine().describe_context(), data);
	m_int_priority_3 = data;
}

void generalplus_gpl951xx_device::mint_ctrl_w(u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: generalplus_gpl951xx_device::mint_ctrl_w %04x\n", machine().describe_context(), data);
	m_misc_int_ctrl = data;
}


u16 generalplus_gpl951xx_device::spi_direct_r(offs_t offset)
{
	// The GPL951xx chips can see a bank of SPI memory as a flat space
	// as they will automatically generate SPI signals for random memory
	// access on demand
	//
	// Emulating it this way is impractical for emulation (DASM wouldn't
	// work) so we just present it as a flat space directly.
	if (!m_spiregion)
		return 0x0000;

	u16 ret = (m_spiregion[((offset * 2) + 0) & (m_spisize-1)]) | (m_spiregion[((offset * 2) + 1) & (m_spisize-1)] << 8);
	return ret;
}

u16 generalplus_gpl951xx_device::spi_direct_bank_r(offs_t offset)
{
	if (!m_spiregion)
		return 0x0000;

	// The window shows the 4MB page of the CPU's view of the flash that the
	// bank register selects, where the flash starts at 0x9000, so page 1
	// continues seamlessly from the end of the directly mapped area. Bank 0
	// acts as bank 1: punirune and tamasmrt read through the window with it
	// as a continuation of the direct area. pockrmsr reads its save from the
	// upper half of its 8MB part with the bank at 2, and pokgoget reads its
	// save from the top of its 32MB part with the bank at 15, which wraps.
	const u32 page = m_spi_bank ? m_spi_bank : 1;
	offset += (page << 21) - 0x9000;

	u16 ret = (m_spiregion[((offset * 2) + 0) & (m_spisize-1)]) | (m_spiregion[((offset * 2) + 1) & (m_spisize-1)] << 8);
	return ret;

}

// The PPU fetches its graphics over its own bus, so unlike CPU reads through
// the banked window at 0x200000, its view of the SPI memory is flat and is not
// affected by the CPU's BankSwitch register (punirune banks the flash for data
// accesses while a game is drawing, which corrupted the fetches when they went
// through the CPU space)
u16 generalplus_gpl951xx_device::flash_r(offs_t offset)
{
	if (!m_spiregion)
		return 0x0000;

	u16 ret = (m_spiregion[((offset * 2) + 0) & (m_spisize-1)]) | (m_spiregion[((offset * 2) + 1) & (m_spisize-1)] << 8);
	return ret;
}

void generalplus_gpl951xx_device::flash_map(address_map &map)
{
	map(0x0000000, 0x7ffffff).r(FUNC(generalplus_gpl951xx_device::flash_r));
}

device_memory_interface::space_config_vector generalplus_gpl951xx_device::memory_space_config() const
{
	auto vec = unsp_20_device::memory_space_config();
	vec.emplace_back(AS_DATA, &m_flash_config);
	return vec;
}

template<int Port>
void generalplus_gpl951xx_device::add_port(address_map &map, u32 base)
{
	map(base + 0x0, base + 0x0).rw(FUNC(generalplus_gpl951xx_device::io_data_r<Port>), FUNC(generalplus_gpl951xx_device::io_data_w<Port>));
	map(base + 0x1, base + 0x1).rw(FUNC(generalplus_gpl951xx_device::io_buffer_r<Port>), FUNC(generalplus_gpl951xx_device::io_buffer_w<Port>));
	map(base + 0x2, base + 0x2).rw(FUNC(generalplus_gpl951xx_device::io_dir_r<Port>), FUNC(generalplus_gpl951xx_device::io_dir_w<Port>));
	map(base + 0x3, base + 0x3).rw(FUNC(generalplus_gpl951xx_device::io_attrib_r<Port>), FUNC(generalplus_gpl951xx_device::io_attrib_w<Port>));
	map(base + 0x4, base + 0x4).rw(FUNC(generalplus_gpl951xx_device::io_drv_r<Port>), FUNC(generalplus_gpl951xx_device::io_drv_w<Port>));
	map(base + 0x5, base + 0x5).rw(FUNC(generalplus_gpl951xx_device::io_mux_r<Port>), FUNC(generalplus_gpl951xx_device::io_mux_w<Port>));
	map(base + 0x6, base + 0x6).rw(FUNC(generalplus_gpl951xx_device::io_latch_r<Port>), FUNC(generalplus_gpl951xx_device::io_latch_w<Port>));
	map(base + 0x7, base + 0x7).rw(FUNC(generalplus_gpl951xx_device::io_keyen_r<Port>), FUNC(generalplus_gpl951xx_device::io_keyen_w<Port>));
}

void generalplus_gpl951xx_device::gpspi_direct_internal_map(address_map &map)
{
	map(0x000000, 0x0027ff).ram().share("mainram");

	map(0x007000, 0x007007).rw(m_spg_video, FUNC(gcm394_base_video_device::tmap2_regs_r), FUNC(gcm394_base_video_device::tmap2_regs_w)); // 7000 - Tx3_X_Position

	map(0x007010, 0x007015).rw(m_spg_video, FUNC(gcm394_base_video_device::tmap0_regs_r), FUNC(gcm394_base_video_device::tmap0_regs_w));
	map(0x007016, 0x00701b).rw(m_spg_video, FUNC(gcm394_base_video_device::tmap1_regs_r), FUNC(gcm394_base_video_device::tmap1_regs_w));
	map(0x00701c, 0x00701c).w(m_spg_video, FUNC(gcm394_base_video_device::vcomp_value_w)); // 701c - VComValue
	map(0x00701d, 0x00701d).w(m_spg_video, FUNC(gcm394_base_video_device::vcomp_offset_w)); // 701d - VComOffset
	map(0x00701e, 0x00701e).w(m_spg_video, FUNC(gcm394_base_video_device::vcomp_step_w)); // 701e - VComStep

	map(0x007020, 0x007020).rw(m_spg_video, FUNC(gcm394_base_video_device::tmap0_tilebase_lsb_r), FUNC(gcm394_base_video_device::tmap0_tilebase_lsb_w));           // 7020 - Segment_Tx1
	map(0x007021, 0x007021).rw(m_spg_video, FUNC(gcm394_base_video_device::tmap1_tilebase_lsb_r), FUNC(gcm394_base_video_device::tmap1_tilebase_lsb_w));           // 7021 - Segment_Tx2
	map(0x007022, 0x007022).rw(m_spg_video, FUNC(gcm394_base_video_device::sprite_7022_gfxbase_lsb_r), FUNC(gcm394_base_video_device::sprite_7022_gfxbase_lsb_w)); // 7022 - Segment_sp
	map(0x007023, 0x007023).rw(m_spg_video, FUNC(gcm394_base_video_device::tmap2_tilebase_lsb_r), FUNC(gcm394_base_video_device::tmap2_tilebase_lsb_w));           // 7023 - Segment_Tx3

	//
	//
	//
	//
	//
	map(0x00702a, 0x00702a).w(m_spg_video, FUNC(gcm394_base_video_device::blending_w)); // 702a - Blending
	map(0x00702b, 0x00702b).rw(m_spg_video, FUNC(gcm394_base_video_device::tmap0_tilebase_msb_r), FUNC(gcm394_base_video_device::tmap0_tilebase_msb_w));           // 702b - Segment_Tx1H
	map(0x00702c, 0x00702c).rw(m_spg_video, FUNC(gcm394_base_video_device::tmap1_tilebase_msb_r), FUNC(gcm394_base_video_device::tmap1_tilebase_msb_w));           // 702c - Segment_Tx2H
	map(0x00702d, 0x00702d).rw(m_spg_video, FUNC(gcm394_base_video_device::sprite_702d_gfxbase_msb_r), FUNC(gcm394_base_video_device::sprite_702d_gfxbase_msb_w)); // 702d - Segment_spH
	map(0x00702e, 0x00702e).rw(m_spg_video, FUNC(gcm394_base_video_device::tmap2_tilebase_msb_r), FUNC(gcm394_base_video_device::tmap2_tilebase_msb_w));           // 702e - Segment_Tx3H

	//
	map(0x007030, 0x007030).rw(m_spg_video, FUNC(gcm394_base_video_device::video_7030_brightness_r), FUNC(gcm394_base_video_device::video_7030_brightness_w)); // 7030 - Fade_Control
	//
	map(0x00703a, 0x00703a).rw(m_spg_video, FUNC(gcm394_base_video_device::video_703a_palettebank_r), FUNC(gcm394_base_video_device::video_703a_palettebank_w)); // 703a - Palette_Control
	//
	map(0x007042, 0x007042).rw(m_spg_video, FUNC(gcm394_base_video_device::sprite_7042_extra_r), FUNC(gcm394_base_video_device::sprite_7042_extra_w)); // 7042 - SControl
	//
	map(0x007050, 0x007050).w(FUNC(generalplus_gpl951xx_device::tft_ctrl_w)); // 7050 - TFT_Ctrl
	map(0x007051, 0x007051).w(FUNC(generalplus_gpl951xx_device::tft_v_width_w)); // 7051 - TFT_V_Width
	map(0x007052, 0x007052).w(FUNC(generalplus_gpl951xx_device::tft_vsync_setup_w)); // 7052 - TFT_VSync_Setup
	map(0x007053, 0x007053).w(FUNC(generalplus_gpl951xx_device::tft_v_start_w)); // 7053 - TFT_V_Start
	map(0x007054, 0x007054).w(FUNC(generalplus_gpl951xx_device::tft_v_end_w)); // 7054 - TFT_V_End
	map(0x007055, 0x007055).w(FUNC(generalplus_gpl951xx_device::tft_h_width_w)); // 7055 - TFT_H_Width
	map(0x007056, 0x007056).w(FUNC(generalplus_gpl951xx_device::tft_hsync_setup_w)); // 7056 - TFT_HSync_Setup
	map(0x007057, 0x007057).w(FUNC(generalplus_gpl951xx_device::tft_h_start_w)); // 7057 - TFT_H_Start
	map(0x007058, 0x007058).w(FUNC(generalplus_gpl951xx_device::tft_h_end_w));  // 7058 - TFT_H_End
	map(0x007059, 0x007059).rw(FUNC(generalplus_gpl951xx_device::tft_rgb_ctrl_r), FUNC(generalplus_gpl951xx_device::tft_rgb_ctrl_w)); // 7059 - TFT_RGB_Ctrl
	map(0x00705a, 0x00705a).r(FUNC(generalplus_gpl951xx_device::tft_status_r)); // 705a - TFT_Status
	map(0x00705b, 0x00705b).w(FUNC(generalplus_gpl951xx_device::tft_memmode_wcmd_w)); // 705b - TFT_MemMode_WCmd
	// 705c - TFT_MemMode_RCmd
	//
	// 705e - STN_PIC_SEG
	// 705f - STN_Ctrl1
	//
	map(0x007062, 0x007062).rw(m_spg_video, FUNC(gcm394_base_video_device::videoirq_source_enable_r), FUNC(gcm394_base_video_device::videoirq_source_enable_w));             // 7062 - TFT_INT_EN
	map(0x007063, 0x007063).rw(m_spg_video, FUNC(gcm394_base_video_device::video_7063_videoirq_source_r), FUNC(gcm394_base_video_device::video_7063_videoirq_source_ack_w)); // 7063 - TFT_INT_CLR
	// 7064 - US_Ctrl
	// 7065 - US_Hscaling
	// 7066 - US_Vscaling
	// 7067 - US_Width
	// 7068 - US_Height
	// 7069 - US_Hoffset
	// 706a - US_Voffset
	//
	map(0x00706c, 0x00706c).w(FUNC(generalplus_gpl951xx_device::tft_v_show_start_w)); // 706c - TFT_V_Show_Start
	map(0x00706d, 0x00706d).w(FUNC(generalplus_gpl951xx_device::tft_v_show_end_w)); // 706d - TFT_V_Show_End
	map(0x00706e, 0x00706e).w(FUNC(generalplus_gpl951xx_device::tft_h_show_start_w)); // 706e - TFT_H_Show_Start
	map(0x00706f, 0x00706f).w(FUNC(generalplus_gpl951xx_device::tft_h_show_end_w)); // 706f - TFT_H_Show_End
	//
	map(0x007070, 0x007070).w(m_spg_video, FUNC(gcm394_base_video_device::video_dma_source_w)); // 7070 - SPDMA_Source
	map(0x007071, 0x007071).w(m_spg_video, FUNC(gcm394_base_video_device::video_dma_dest_w));   // 7071 - SPDMA_Target
	map(0x007072, 0x007072).rw(m_spg_video, FUNC(gcm394_base_video_device::video_dma_size_busy_r), FUNC(gcm394_base_video_device::video_dma_size_trigger_w)); // 7072 - SPDMA_Number
	// 7073 - HB_Ctrl
	// 7074 - HB_GO
	//
	// 707d - BLD_Color
	//
	map(0x00707e, 0x00707e).w(m_spg_video, FUNC(gcm394_base_video_device::ppu_ram_bank_w));    // 707e - PPU_RAM_BANK
	map(0x00707f, 0x00707f).rw(m_spg_video, FUNC(gcm394_base_video_device::ppu_enable_r), FUNC(gcm394_base_video_device::ppu_enable_w));// 707f - PPU_Enable
	//
	// 7080 - STN_SEG
	// 7081 - STN_COM
	// 7082 - STN_PIC_COM
	// 7083 - STN_CPWait
	// 7084 - STN_Ctrl2
	// 7085 - STN_GTG_SEG
	// 7086 - STN_GTG_COM
	//
	map(0x0070b4, 0x0070b9).rw(m_spg_video, FUNC(gcm394_base_video_device::tmap_ptr_msb_r), FUNC(gcm394_base_video_device::tmap_ptr_msb_w)); // 70b4 - Tx1_N_PTRH, Tx1_A_PTRH ... 70b9 - Tx3_A_PTRH
	//
	map(0x0070db, 0x0070db).w(FUNC(generalplus_gpl951xx_device::free_height_w)); // 70db - Free_Height
	map(0x0070dc, 0x0070dc).w(FUNC(generalplus_gpl951xx_device::free_width_w)); // 70dc - Free_Width
	//
	map(0x0070e0, 0x0070e0).r(m_spg_video, FUNC(gcm394_base_video_device::video_70e0_prng_r)); // 70e0 - Random0 (15-bit)
	// 70e1 - Random1 (15-bit)
	//
	map(0x007100, 0x0071ff).ram().share("rowscroll"); // 7100 to 71ff - Tx_Hvoffset
	map(0x007200, 0x0072ff).ram().share("rowzoom"); // 7200 to 72ff - HCMValue
	map(0x007300, 0x0073ff).rw(m_spg_video, FUNC(gcm394_base_video_device::palette_r), FUNC(gcm394_base_video_device::palette_w)); // 7300 to 73ff - Palette (banked)
	map(0x007400, 0x0077ff).rw(m_spg_video, FUNC(gcm394_base_video_device::spriteram_r), FUNC(gcm394_base_video_device::spriteram_w)); // 7400 to 74ff - Sprite Ram (banked)
	//
	// 7800 - BodyID
	// 7801 - unused
	map(0x007802, 0x007802).r(FUNC(generalplus_gpl951xx_device::pwrkey_state_r)); // 7802 - PwrKey_State
	map(0x007803, 0x007803).rw(FUNC(generalplus_gpl951xx_device::sys_ctrl_r), FUNC(generalplus_gpl951xx_device::sys_ctrl_w)); // 7803 - SYS_CTRL (seems quite different between SoCs)
	map(0x007804, 0x007804).rw(FUNC(generalplus_gpl951xx_device::clk_ctrl0_r), FUNC(generalplus_gpl951xx_device::clk_ctrl0_w)); // 7804 - CLK_Ctrl0
	// 7805 - CLK_Ctrl1
	// 7806 - Reset_Flag
	map(0x007807, 0x007807).w(FUNC(generalplus_gpl951xx_device::clock_ctrl_w)); // 7807 - Clock_Ctrl
	// 7808 - LVR_Ctrl
	map(0x007809, 0x007809).rw(FUNC(generalplus_gpl951xx_device::pm_ctrl_r), FUNC(generalplus_gpl951xx_device::pm_ctrl_w)); // 7809 - PM_Ctrl
	map(0x00780a, 0x00780a).w(FUNC(generalplus_gpl951xx_device::watchdog_ctrl_w)); // 780a - Watchdog_Ctrl
	map(0x00780b, 0x00780b).nopw(); // Watchdog_Clear
	// 780c - WAIT
	map(0x00780d, 0x00780d).w(FUNC(generalplus_gpl951xx_device::halt_w)); // 780d - HALT
	// 780e - unused
	map(0x00780f, 0x00780f).r(FUNC(generalplus_gpl951xx_device::power_state_r)); // 780f - Power_State
	map(0x007810, 0x007810).rw(FUNC(generalplus_gpl951xx_device::spi_bank_r), FUNC(generalplus_gpl951xx_device::spi_bank_w)); // 7810 - BankSwitch
	// 7811 - unused
	// 7812 - unused
	// 7813 - unused
	// 7814 - unused
	// 7815 - unused
	// 7816 - unused
	map(0x007817, 0x007817).rw(FUNC(generalplus_gpl951xx_device::pllsel_r), FUNC(generalplus_gpl951xx_device::pllsel_w)); // 7817 - PLL_Sel
	map(0x007818, 0x007818).rw(FUNC(generalplus_gpl951xx_device::pllclkwait_r), FUNC(generalplus_gpl951xx_device::pllclkwait_w)); // 7818 - PLLWaitCLK
	map(0x007819, 0x007819).rw(FUNC(generalplus_gpl951xx_device::cache_ctrl_r), FUNC(generalplus_gpl951xx_device::cache_ctrl_w)); // 7819 - Cache_Ctrl
	// 781a - Cache_HitRate
	// 781b - unused
	// 781c - unused
	// 781d - unused
	// 781e - unused
	// 781f - SYS_Misc

	// 7825 - Unexpect_Flag

	// 7830 - CHECKSUM0_LB
	// 7831 - CHECKSUM1_LB
	// 7832 - CHECKSUM0_HB
	// 7833 - CHECKSUM1_HB
	//
	map(0x007840, 0x007840).rw(FUNC(generalplus_gpl951xx_device::spi_improve_r), FUNC(generalplus_gpl951xx_device::spi_improve_w));// 7840 - P_SPI_Improve
	//
	// 7848 - ECC_LPRL_HB
	// 7849 - ECC_LPRH_HB
	// 784a - ECC_CPR_HB
	// 784b - ECC_LPR_CKL_HB
	// 784c - ECC_LPR_CKH_HB
	// 784d - ECC_CPCKR_HB
	// 784e - ECC_ERR0_HB
	// 784f - ECC_ERR1_HB

	// 7850 - NF_Ctrl
	// 7851 - NF_CMD
	// 7852 - NF_AddrL
	// 7853 - NF_AddrH
	// 7854 - NF_Data
	// 7855 - NF_INT_Ctrl
	// 7856 - unused            or BCH_Control
	// 7857 - ECC_Ctrl
	// 7858 - ECC_LPRL_LB     or BCH_Error
	// 7859 - ECC_LPRH_LB     or BCH_Parity0
	// 785a - ECC_CPR_LB      or BCH_Parity1
	// 785b - ECC_LPR_CKL_LB  or BCH_Parity2
	// 785c - ECC_LPR_CKH_LB  or BCH_Parity3
	// 785d - ECC_CPCKR_LB    or BCH_Parity4
	// 785e - ECC_ERR0_LB     or BCH_Parity5
	// 785f - ECC_ERR1_LB     or BCH_Parity6

	// Ports addresses on GPL951xx have more logical arrangement compared to GPL162xx
	// and there is an additional 'Port F'

	add_port<0>(map, 0x007860); // 0x7860 - 0x7867 - Port A
	add_port<1>(map, 0x007868); // 0x7868 - 0x786f - Port B
	add_port<2>(map, 0x007870); // 0x7870 - 0x7877 - Port C
	add_port<3>(map, 0x007878); // 0x7878 - 0x787f - Port D
	add_port<4>(map, 0x007880); // 0x7880 - 0x7887 - Port E
	add_port<5>(map, 0x007888); // 0x7888 - 0x788f - Port F

	map(0x0078a0, 0x0078a0).rw(FUNC(generalplus_gpl951xx_device::int_status1_r), FUNC(generalplus_gpl951xx_device::int_status1_w)); // 78a0 - INT_Status1
	map(0x0078a1, 0x0078a1).rw(FUNC(generalplus_gpl951xx_device::int_status2_r), FUNC(generalplus_gpl951xx_device::int_status2_w)); // 78a1 - INT_Status2
	map(0x0078a2, 0x0078a2).rw(FUNC(generalplus_gpl951xx_device::int_status3_r), FUNC(generalplus_gpl951xx_device::int_status3_w)); // 78a2 - INT_Status3
	map(0x0078a3, 0x0078a3).rw(FUNC(generalplus_gpl951xx_device::int_priority_1_r), FUNC(generalplus_gpl951xx_device::int_priority_1_w)); // 78a3 - INT_Priority1
	map(0x0078a4, 0x0078a4).rw(FUNC(generalplus_gpl951xx_device::int_priority_2_r), FUNC(generalplus_gpl951xx_device::int_priority_2_w)); // 78a4 - INT_Priority2
	map(0x0078a5, 0x0078a5).rw(FUNC(generalplus_gpl951xx_device::int_priority_3_r), FUNC(generalplus_gpl951xx_device::int_priority_3_w)); // 78a5 - INT_Priority3
	map(0x0078a6, 0x0078a6).w(FUNC(generalplus_gpl951xx_device::mint_ctrl_w)); // 78a6 - MINT_Ctrl
	map(0x0078a7, 0x0078a7).rw(FUNC(generalplus_gpl951xx_device::key_change_enable1_r), FUNC(generalplus_gpl951xx_device::key_change_enable1_w)); // 78a7 - IOA/IOB key change wake enable
	map(0x0078aa, 0x0078aa).rw(FUNC(generalplus_gpl951xx_device::key_change_enable2_r), FUNC(generalplus_gpl951xx_device::key_change_enable2_w)); // 78aa - IOE/IOF key change wake enable
	map(0x0078ab, 0x0078ab).rw(FUNC(generalplus_gpl951xx_device::key_change_status1_r), FUNC(generalplus_gpl951xx_device::key_change_status1_w)); // 78ab - IOA/IOB key change wake status
	map(0x0078ae, 0x0078ae).rw(FUNC(generalplus_gpl951xx_device::key_change_status2_r), FUNC(generalplus_gpl951xx_device::key_change_status2_w)); // 78ae - IOE/IOF key change wake status
	// 78a7 - IOAB_KCIEN
	// 78a8 - IOC_KCIEN
	// 78a9 - IOE_KCIEN
	// 78aa - IOF_KCIEN
	// 78ab - IOAB_KCIFC
	// 78ac - IOC_ KCIFC
	// 78ad - IOE_ KCIFC
	// 78ae - IOF_ KCIFC

	map(0x0078b0, 0x0078b0).rw(m_gpl_timebase, FUNC(gpl_timebase_device::timebasea_ctrl_r), FUNC(gpl_timebase_device::timebasea_ctrl_w));  // 78b0 TimeBase A Control Register (P_TimeBaseA_Ctrl)
	map(0x0078b1, 0x0078b1).rw(m_gpl_timebase, FUNC(gpl_timebase_device::timebaseb_ctrl_r), FUNC(gpl_timebase_device::timebaseb_ctrl_w));  // 78b1 TimeBase B Control Register (P_TimeBaseB_Ctrl)
	map(0x0078b2, 0x0078b2).rw(m_gpl_timebase, FUNC(gpl_timebase_device::timebasec_ctrl_r), FUNC(gpl_timebase_device::timebasec_ctrl_w));  // 78b2 TimeBase C Control Register (P_TimeBaseC_Ctrl)

	map(0x0078b8, 0x0078b8).w(m_gpl_timebase, FUNC(gpl_timebase_device::timebase_reset_w)); // 78b8 - TimeBase_Reset

	map(0x0078c0, 0x0078c0).rw(FUNC(generalplus_gpl951xx_device::i2c_ctrl_r), FUNC(generalplus_gpl951xx_device::i2c_ctrl_w)); // 78c0 - I2C_Ctrl
	map(0x0078c1, 0x0078c1).rw(FUNC(generalplus_gpl951xx_device::i2c_status_r), FUNC(generalplus_gpl951xx_device::i2c_status_w)); // 78c1 - I2C_Status
	map(0x0078c2, 0x0078c2).lrw16(NAME([this]() { return m_i2c_address; }), NAME([this](u16 data) { m_i2c_address = data; })); // 78c2 - I2C_Address, for slave mode
	map(0x0078c3, 0x0078c3).lrw16(NAME([this]() { return m_i2c_data; }), NAME([this](u16 data) { m_i2c_data = data & 0x00ff; })); // 78c3 - I2C_Data
	map(0x0078c4, 0x0078c4).lrw16(NAME([this]() { return m_i2c_debounce; }), NAME([this](u16 data) { m_i2c_debounce = data; })); // 78c4 - I2C_Debounce
	map(0x0078c5, 0x0078c5).lrw16(NAME([this]() { return m_i2c_clk; }), NAME([this](u16 data) { m_i2c_clk = data; })); // 78c5 - I2C_Clk
	map(0x0078c6, 0x0078c6).lrw16(NAME([this]() { return m_i2c_misc; }), NAME([this](u16 data) { i2c_misc_w(data); })); // 78c6 - I2C_MISC

	// Timer G
	map(0x0078e0, 0x0078e0).rw(FUNC(generalplus_gpl951xx_device::timer_ctrl_r<6>), FUNC(generalplus_gpl951xx_device::timer_ctrl_w<6>)); // 78e0 - timerg_Ctrl
	// 78e1
	map(0x0078e2, 0x0078e2).rw(FUNC(generalplus_gpl951xx_device::timer_preload_r<6>), FUNC(generalplus_gpl951xx_device::timer_preload_w<6>)); // 78e2 - timerg_Preload
	// 78e3
	map(0x0078e4, 0x0078e4).r(FUNC(generalplus_gpl951xx_device::timer_upcount_r<6>)); // 78e4 - TimerG_UpCount
	// 78e5
	// 78e6
	// 78e7

	// Timer H
	map(0x0078e8, 0x0078e8).rw(FUNC(generalplus_gpl951xx_device::timer_ctrl_r<7>), FUNC(generalplus_gpl951xx_device::timer_ctrl_w<7>)); // timerh_Ctrl
	// 78e9
	map(0x0078ea, 0x0078ea).rw(FUNC(generalplus_gpl951xx_device::timer_preload_r<7>), FUNC(generalplus_gpl951xx_device::timer_preload_w<7>)); // 78ea - timerh_Preload
	// 78eb
	map(0x0078ec, 0x0078ec).r(FUNC(generalplus_gpl951xx_device::timer_upcount_r<7>)); // 78ec - TimerH_UpCount
	// 78ed
	// 78ee
	// 78ef

	map(0x0078f0, 0x0078f0).rw(m_gpl_chx, FUNC(gpl_chx_device::cha_ctrl_r), FUNC(gpl_chx_device::cha_ctrl_w)); // 78f0 - CHA_Ctrl
	map(0x0078f1, 0x0078f1).rw(m_gpl_chx, FUNC(gpl_chx_device::cha_data_r), FUNC(gpl_chx_device::cha_data_w)); // 78f1 - CHA_Data
	map(0x0078f2, 0x0078f2).rw(m_gpl_chx, FUNC(gpl_chx_device::cha_fifo_r), FUNC(gpl_chx_device::cha_fifo_w)); // 78f2 - CHA_FIFO
	// 78f3
	// 78f4
	// 78f5
	// 78f6
	// 78f7
	map(0x0078f8, 0x0078f8).rw(m_gpl_chx, FUNC(gpl_chx_device::chb_ctrl_r), FUNC(gpl_chx_device::chb_ctrl_w)); // 78f8 - CHB_Ctrl
	map(0x0078f9, 0x0078f9).rw(m_gpl_chx, FUNC(gpl_chx_device::chb_data_r), FUNC(gpl_chx_device::chb_data_w)); // 78f9 - CHB_Data
	map(0x0078fa, 0x0078fa).rw(m_gpl_chx, FUNC(gpl_chx_device::chb_fifo_r), FUNC(gpl_chx_device::chb_fifo_w)); // 78fa - CHB_FIFO
	// 78fb
	// 78fc
	// 78fd
	// 78fe
	// 78ff

	// 7900 - UART_Data
	// 7901 - UART_RXStatus
	// 7902 - UAR_Ctrl
	// 7903 - UART_BaudRate
	// 7904 - UART_Status
	// 7905 - UART_FIFO
	// 7906 - UART_TXDelay

	// 7920 - SPI1_Ctrl
	// 7921 - SPI1_TXStatus
	// 7922 - SPI1_TXData
	// 7923 - SPI1_RXStatus
	// 7924 - SPI1_RXData
	// 7925 - SPI1_Misc

	map(0x007940, 0x007940).rw(FUNC(generalplus_gpl951xx_device::spi0_ctrl_r), FUNC(generalplus_gpl951xx_device::spi0_ctrl_w)); // 7940 - SPI0_Ctrl
	map(0x007941, 0x007941).rw(FUNC(generalplus_gpl951xx_device::spi0_txstatus_r), FUNC(generalplus_gpl951xx_device::spi0_txstatus_w)); // 7941 - SPI0_TXStatus
	map(0x007942, 0x007942).w(FUNC(generalplus_gpl951xx_device::spi0_txdata_w)); // 7942 - SPI0_TXData
	map(0x007943, 0x007943).rw(FUNC(generalplus_gpl951xx_device::spi0_rxstatus_r), FUNC(generalplus_gpl951xx_device::spi0_rxstatus_w)); // 7943 - SPI0_RXStatus
	map(0x007944, 0x007944).r(FUNC(generalplus_gpl951xx_device::spi0_rxdata_r)); // 7944 - SPI0_RXData
	map(0x007945, 0x007945).rw(FUNC(generalplus_gpl951xx_device::spi0_misc_r), FUNC(generalplus_gpl951xx_device::spi0_misc_w)); // 7945 - SPI0_Misc

	// 79a0 - ADC_Setup
	map(0x0079a1, 0x0079a1).rw(FUNC(generalplus_gpl951xx_device::madc_ctrl_r), FUNC(generalplus_gpl951xx_device::madc_ctrl_w)); // 79a1 - MADC_Ctrl
	map(0x0079a2, 0x0079a2).r(FUNC(generalplus_gpl951xx_device::madc_data_r)); // 79a2 - MADC_Data
	// 79a3 - ASADC_Ctrl
	// 79a4 - ASDAC_Data
	// 79a5
	// 79a6 - ADC_LineCH_En
	// 79a7 - ADC_SH_Wait

	map(0x0079b0, 0x0079bf).rw(FUNC(generalplus_gpl951xx_device::micadc_r), FUNC(generalplus_gpl951xx_device::micadc_w)); // 79b0 - 79bf - MIC ADC, see micadc_r

	map(0x0079f0, 0x0079f0).w(m_rtc, FUNC(gpl951xx_rtc_device::rtc_ctrl_w)); // 79f0 - RTC_Ctrl
	map(0x0079f1, 0x0079f1).w(m_rtc, FUNC(gpl951xx_rtc_device::rtc_addr_w)); // 79f1 - RTC_Addr
	map(0x0079f2, 0x0079f2).w(m_rtc, FUNC(gpl951xx_rtc_device::rtc_writedata_w)); // 79f2 - RTC_WriteData
	map(0x0079f3, 0x0079f3).w(m_rtc, FUNC(gpl951xx_rtc_device::rtc_request_w)); // 79f3 - RTC_Request
	map(0x0079f4, 0x0079f4).r(m_rtc, FUNC(gpl951xx_rtc_device::rtc_ready_r)); // RTC_Ready
	map(0x0079f5, 0x0079f5).r(m_rtc, FUNC(gpl951xx_rtc_device::rtc_readdata_r)); // RTC_ReadData
	// 79f6
	// 79f7
	// 79f8
	// 79fa
	// 79fb - RTC_ClkDiv

	// Timer A
	map(0x007a00, 0x007a00).rw(FUNC(generalplus_gpl951xx_device::timer_ctrl_r<0>), FUNC(generalplus_gpl951xx_device::timer_ctrl_w<0>)); // 7a00 - TimerA_Ctrl
	map(0x007a01, 0x007a01).rw(FUNC(generalplus_gpl951xx_device::timer_ccpb_ctrl_r<0>), FUNC(generalplus_gpl951xx_device::timer_ccpb_ctrl_w<0>)); // 7a01 - TimerA_CCPB_Ctrl
	map(0x007a02, 0x007a02).rw(FUNC(generalplus_gpl951xx_device::timer_preload_r<0>), FUNC(generalplus_gpl951xx_device::timer_preload_w<0>)); // 7a02 - TimerA_Preload
	map(0x007a03, 0x007a03).rw(FUNC(generalplus_gpl951xx_device::timer_ccpb_r<0>), FUNC(generalplus_gpl951xx_device::timer_ccpb_w<0>)); // 7a03 - TimerA_CCPB_Reg
	map(0x007a04, 0x007a04).r(FUNC(generalplus_gpl951xx_device::timer_upcount_r<0>)); // 7a04 - TimerA_UpCount

	// Timer B
	map(0x007a08, 0x007a08).rw(FUNC(generalplus_gpl951xx_device::timer_ctrl_r<1>), FUNC(generalplus_gpl951xx_device::timer_ctrl_w<1>)); // 7a08 - TimerB_Ctrl
	map(0x007a09, 0x007a09).rw(FUNC(generalplus_gpl951xx_device::timer_ccpb_ctrl_r<1>), FUNC(generalplus_gpl951xx_device::timer_ccpb_ctrl_w<1>)); // 7a09 - TimerB_CCPB_Ctrl
	map(0x007a0a, 0x007a0a).rw(FUNC(generalplus_gpl951xx_device::timer_preload_r<1>), FUNC(generalplus_gpl951xx_device::timer_preload_w<1>)); // 7a0a - TimerB_Preload
	map(0x007a0b, 0x007a0b).rw(FUNC(generalplus_gpl951xx_device::timer_ccpb_r<1>), FUNC(generalplus_gpl951xx_device::timer_ccpb_w<1>)); // 7a0b - TimerB_CCPB_Reg
	map(0x007a0c, 0x007a0c).r(FUNC(generalplus_gpl951xx_device::timer_upcount_r<1>)); // 7a0c - TimerB_UpCount

	// Timer C
	map(0x007a10, 0x007a10).rw(FUNC(generalplus_gpl951xx_device::timer_ctrl_r<2>), FUNC(generalplus_gpl951xx_device::timer_ctrl_w<2>)); // 7a10 - TimerC_Ctrl
	map(0x007a11, 0x007a11).rw(FUNC(generalplus_gpl951xx_device::timer_ccpb_ctrl_r<2>), FUNC(generalplus_gpl951xx_device::timer_ccpb_ctrl_w<2>)); // 7a11 - TimerC_CCPB_Ctrl
	map(0x007a12, 0x007a12).rw(FUNC(generalplus_gpl951xx_device::timer_preload_r<2>), FUNC(generalplus_gpl951xx_device::timer_preload_w<2>)); // 7a12 - TimerC_Preload
	map(0x007a13, 0x007a13).rw(FUNC(generalplus_gpl951xx_device::timer_ccpb_r<2>), FUNC(generalplus_gpl951xx_device::timer_ccpb_w<2>)); // 7a13 - TimerC_CCPB_Reg
	map(0x007a14, 0x007a14).r(FUNC(generalplus_gpl951xx_device::timer_upcount_r<2>)); // 7a14 - TimerC_UpCount

	// Timer D
	map(0x007a18, 0x007a18).rw(FUNC(generalplus_gpl951xx_device::timer_ctrl_r<3>), FUNC(generalplus_gpl951xx_device::timer_ctrl_w<3>)); // 7a18 - TimerD_Ctrl
	map(0x007a19, 0x007a19).rw(FUNC(generalplus_gpl951xx_device::timer_ccpb_ctrl_r<3>), FUNC(generalplus_gpl951xx_device::timer_ccpb_ctrl_w<3>)); // 7a19 - TimerD_CCPB_Ctrl
	map(0x007a1a, 0x007a1a).rw(FUNC(generalplus_gpl951xx_device::timer_preload_r<3>), FUNC(generalplus_gpl951xx_device::timer_preload_w<3>)); // 7a1a - TimerD_Preload
	map(0x007a1b, 0x007a1b).rw(FUNC(generalplus_gpl951xx_device::timer_ccpb_r<3>), FUNC(generalplus_gpl951xx_device::timer_ccpb_w<3>)); // 7a1b - TimerD_CCPB_Reg
	map(0x007a1c, 0x007a1c).r(FUNC(generalplus_gpl951xx_device::timer_upcount_r<3>)); // 7a1c - TimerD_UpCount

	// Timers E & F
	map(0x007a20, 0x007a20).rw(FUNC(generalplus_gpl951xx_device::timer_ctrl_r<4>), FUNC(generalplus_gpl951xx_device::timer_ctrl_w<4>)); // 7a20 - TimerE_Ctrl
	map(0x007a21, 0x007a21).rw(FUNC(generalplus_gpl951xx_device::timer_ctrl_r<5>), FUNC(generalplus_gpl951xx_device::timer_ctrl_w<5>)); // 7a21 - TimerF_Ctrl
	map(0x007a22, 0x007a22).rw(FUNC(generalplus_gpl951xx_device::timer_ccpb_ctrl_r<4>), FUNC(generalplus_gpl951xx_device::timer_ccpb_ctrl_w<4>)); // 7a22 - TimerE_CCPB_Ctrl
	map(0x007a23, 0x007a23).rw(FUNC(generalplus_gpl951xx_device::timer_ccpb_ctrl_r<5>), FUNC(generalplus_gpl951xx_device::timer_ccpb_ctrl_w<5>)); // 7a23 - TimerF_CCPB_Ctrl
	map(0x007a24, 0x007a24).rw(FUNC(generalplus_gpl951xx_device::timer_preload_r<4>), FUNC(generalplus_gpl951xx_device::timer_preload_w<4>)); // 7a24 - TimerE_Preload
	map(0x007a25, 0x007a25).rw(FUNC(generalplus_gpl951xx_device::timer_preload_r<5>), FUNC(generalplus_gpl951xx_device::timer_preload_w<5>)); // 7a25 - TimerF_Preload
	// 7a26 - TimerEF_CCPB4_Reg (differs between GPL951xx models)
	// 7a27 - TimerEF_CCPB5_Reg (differs between GPL951xx models)
	// 7a28 - TimerEF_CCPB6_Reg (differs between GPL951xx models - doesn't exist on 'B')
	// 7a29 - TimerEF_CCPB7_Reg (differs between GPL951xx models - doesn't exist on 'B')
	map(0x007a2a, 0x007a2a).r(FUNC(generalplus_gpl951xx_device::timer_upcount_r<4>)); // 7a2a - TimerE_UpCount
	map(0x007a2b, 0x007a2b).r(FUNC(generalplus_gpl951xx_device::timer_upcount_r<5>)); // 7a2b - TimerF_UpCount
	// 7a2c - TimerEF_CCPB_Sel (differs between GPL951xx models - 2 bits on 'B', 4 bits on GPL95100UA/GPL95101UA)

	// 7a40 - USBD_Config
	// 7a41 - USBD_Function
	// 7a42 - USBD_PMR
	// 7a43 - USBD_EP0Data
	// 7a44 - USBD_BIData
	// 7a45 - USBD_BOData
	// 7a46 - USBD_INTINData
	// 7a47 - USBD_EPEvent
	// 7a48 - USBD_GLOINT
	// 7a49 - USBD_INTEN
	// 7a4a - USBD_INT
	// 7a4b - USBD_SCI NTEN
	// 7a4c - USBD_SCINT
	// 7a4d - USBD_EPAutoSet
	// 7a4e - USBD_EPSetStall
	// 7a4f - USBD_EPBufClear
	// 7a50 - USBD_EPEvntClear
	// 7a51 - USBD_EP0WrtCount
	// 7a52 - USBD_BOWrtCount
	// 7a53 - USBD_EP0BufPointer
	// 7a54 - USBD_BIBufPointer
	// 7a55 - USBD_BOBufPointer
	// 7a56 - USBD_EP0RTR
	// 7a57 - USBD_EP0RR
	// 7a58 - USBD_EP0VR
	// 7a59 - USBD_EP0IR
	// 7a5a - USBD_EP0LR
	//
	// 7a60 - USBD_DMAWrtCountL
	// 7a61 - USBD_DMAWrtCountH
	// 7a62 - USBD_DMAAckL
	// 7a63 - USBD_DMAAckH
	// 7a64 - USBD_EPStall
	//
	// 7a67 - USBD_Device
	// 7a68 - USBD_NullPkt
	// 7a69 - USBD_DMAINT
	//
	// 7a6c - USBD_INTF

	map(0x007a80, 0x007a87).rw(m_gpl_dma, FUNC(gpl_dma_device::system_dma_params_channel0_r), FUNC(gpl_dma_device::system_dma_params_channel0_w));
	map(0x007a88, 0x007a8f).rw(m_gpl_dma, FUNC(gpl_dma_device::system_dma_params_channel1_r), FUNC(gpl_dma_device::system_dma_params_channel1_w));
	//
	// 7ab0 - DMA_SPRISize0
	// 7ab1 - DMA_SPRISize1
	//
	// 7abd - DMA_LineLength
	map(0x007abe, 0x007abe).rw(m_gpl_dma, FUNC(gpl_dma_device::system_dma_memtype_r), FUNC(gpl_dma_device::system_dma_memtype_w)); // 7abe - DMA_SS
	map(0x007abf, 0x007abf).rw(m_gpl_dma, FUNC(gpl_dma_device::system_dma_status_r), FUNC(gpl_dma_device::system_dma_status_w)); // 7abf - DMA_INT
	//
	map(0x007ac0, 0x007ac0).rw(FUNC(generalplus_gpl951xx_device::cts_ctrl1_r), FUNC(generalplus_gpl951xx_device::cts_ctrl1_w)); // 7ac0 - CTS_Ctrl1
	map(0x007ac1, 0x007ac1).lrw16(NAME([this]() { return m_cts_ch; }), NAME([this](u16 data) { m_cts_ch = data; })); // 7ac1 - CTS_CH
	map(0x007ac2, 0x007ac2).lrw16(NAME([this]() { return m_cts_div; }), NAME([this](u16 data) { m_cts_div = data; })); // 7ac2 - CTS_DIV
	map(0x007ac3, 0x007ac3).lrw16(NAME([this]() { return m_cts_cycle; }), NAME([this](u16 data) { m_cts_cycle = data; })); // 7ac3 - CTS_CYCLE
	map(0x007ac4, 0x007ac4).lrw16(NAME([this]() { return m_cts_ctrl2; }), NAME([this](u16 data) { m_cts_ctrl2 = data; })); // 7ac4 - CTS_Ctrl2
	map(0x007ac5, 0x007ac5).rw(FUNC(generalplus_gpl951xx_device::cts_status_r), FUNC(generalplus_gpl951xx_device::cts_status_w)); // 7ac5 - CTS_Status
	map(0x007ac6, 0x007ac6).lrw16(NAME([this]() { return m_cts_ctrl3; }), NAME([this](u16 data) { m_cts_ctrl3 = data; })); // 7ac6 - CTS_Ctrl3
	//
	// 7ac8 - CTS_FIFOLevel
	map(0x007ac9, 0x007ac9).r(FUNC(generalplus_gpl951xx_device::cts_cnt_r)).nopw(); // 7ac9 - CTS_CNT, the game writes 0 before each read

	map(0x007af0, 0x007af0).rw(FUNC(generalplus_gpl951xx_device::byte_swap_r), FUNC(generalplus_gpl951xx_device::byte_swap_w)); // Byte_Swap
	// 7af1 - Nibble_Swap
	// 7af2 - TwoBit_Swap
	// 7af3 - Bit_Reverse

	// 7b20 - KS_Ctrl1
	// 7b21 - KS_Ctrl2
	//
	// 7b28 - KS_Data0
	// 7b29 - KS_Data1
	// 7b2a - KS_Data2
	// 7b2b - KS_Data3
	// 7b2c - KS_Data4
	// 7b2d - KS_Data5
	// 7b2e - KS_Data6
	// 7b2f - KS_Data7
	// 7b30 - KS_Data8
	// 7b31 - KS_Data9
	// 7b32 - KS_Data10

	map(0x007b40, 0x007b40).rw(FUNC(generalplus_gpl951xx_device::spifc_ctrl_r), FUNC(generalplus_gpl951xx_device::spifc_ctrl_w)); // SPIFC_Ctrl1
	map(0x007b41, 0x007b41).rw(FUNC(generalplus_gpl951xx_device::spifc_cmd_r), FUNC(generalplus_gpl951xx_device::spifc_cmd_w)); // SPIFC_CMD
	map(0x007b42, 0x007b42).rw(FUNC(generalplus_gpl951xx_device::spifc_para_r), FUNC(generalplus_gpl951xx_device::spifc_para_w)); // SPIFC_PARA
	map(0x007b43, 0x007b43).rw(FUNC(generalplus_gpl951xx_device::spifc_addrl_r), FUNC(generalplus_gpl951xx_device::spifc_addrl_w)); // 7b43 - SPIFC_ADDRL
	map(0x007b44, 0x007b44).rw(FUNC(generalplus_gpl951xx_device::spifc_addrh_r), FUNC(generalplus_gpl951xx_device::spifc_addrh_w)); // 7b44 - SPIFC_ADDRH
	map(0x007b45, 0x007b45).rw(FUNC(generalplus_gpl951xx_device::spifc_txdat_r), FUNC(generalplus_gpl951xx_device::spifc_txdat_w)); // 7b45 - SPIFC_TX_Dat
	map(0x007b46, 0x007b46).rw(FUNC(generalplus_gpl951xx_device::spifc_rxdat_r), FUNC(generalplus_gpl951xx_device::spifc_rxdat_w)); // SPIFC_RX_Data - values must be written and read from here, but is there any transformation?
	map(0x007b47, 0x007b47).rw(FUNC(generalplus_gpl951xx_device::spifc_tx_bc_r), FUNC(generalplus_gpl951xx_device::spifc_tx_bc_w)); // SPIFC_TX_BC
	map(0x007b48, 0x007b48).rw(FUNC(generalplus_gpl951xx_device::spifc_rx_bc_r), FUNC(generalplus_gpl951xx_device::spifc_rx_bc_w)); // SPIFC_RX_BC
	map(0x007b49, 0x007b49).rw(FUNC(generalplus_gpl951xx_device::spifc_timing_r), FUNC(generalplus_gpl951xx_device::spifc_timing_w)); // SPIFC_TIMING
	// 7b4a
	map(0x007b4b, 0x007b4b).rw(FUNC(generalplus_gpl951xx_device::spifc_ctrl2_r), FUNC(generalplus_gpl951xx_device::spifc_ctrl2_w)); // 7b4b - SPIFC_Ctrl2


	map(0x007b80, 0x007bbf).rw(m_spg_audio, FUNC(sunplus_gcm394_audio_device::control_r), FUNC(sunplus_gcm394_audio_device::control_w));
	map(0x007c00, 0x007dff).rw(m_spg_audio, FUNC(sunplus_gcm394_audio_device::audio_r), FUNC(sunplus_gcm394_audio_device::audio_w));
	map(0x007e00, 0x007fff).rw(m_spg_audio, FUNC(sunplus_gcm394_audio_device::audio_phase_r), FUNC(sunplus_gcm394_audio_device::audio_phase_w));

	map(0x008000, 0x008fff).rom().region("internal", 0);

	map(0x009000, 0x1fffff).r(FUNC(generalplus_gpl951xx_device::spi_direct_r));
	map(0x200000, 0x3fffff).r(FUNC(generalplus_gpl951xx_device::spi_direct_bank_r));
}

void generalplus_gpl951xx_device::update_interrupts(int state)
{
	// the RTC shares IRQ7 with timebases A and B unless INT_Priority2 promotes it to the FIQ
	const bool rtc_irq = m_rtc->irq_pending();
	const bool rtc_fiq = (m_int_priority_2 & 0x0002) != 0;

	if (m_gpl_timebase->timebase_irq_flag<0>() || m_gpl_timebase->timebase_irq_flag<1>() || (rtc_irq && !rtc_fiq))
	{
		set_state_unsynced(UNSP_IRQ7_LINE, ASSERT_LINE);
	}
	else
	{
		set_state_unsynced(UNSP_IRQ7_LINE, CLEAR_LINE);
	}

	// the CTS shares IRQ6 with timebase C
	if (m_gpl_timebase->timebase_irq_flag<2>() || cts_irq_pending())
	{
		set_state_unsynced(UNSP_IRQ6_LINE, ASSERT_LINE);
	}
	else
	{
		set_state_unsynced(UNSP_IRQ6_LINE, CLEAR_LINE);
	}

	// the timers are serviced on IRQ4, unless the INT_Priority3 bit that
	// matches their INT_Status3 bit promotes them to the FIQ (tamasmrt reads
	// the microphone on Timer F's FIQ)
	u16 timer_irqs = 0;
	for (int i = 0; i < 8; i++)
		if ((m_timer_ctrl[i] & 0xc000) == 0xc000)
			timer_irqs |= 0x0100 << i;

	if (timer_irqs & ~m_int_priority_3)
	{
		set_state_unsynced(UNSP_IRQ4_LINE, ASSERT_LINE);
	}
	else
	{
		set_state_unsynced(UNSP_IRQ4_LINE, CLEAR_LINE);
	}

	// the MIC ADC FIFO full interrupt is serviced on IRQ1, unless INT_Priority2
	// promotes it to the FIQ
	const bool micadc_irq = (m_micadc_regs[0x3] & 0xc000) == 0xc000;
	const bool micadc_fiq = BIT(m_int_priority_2, 0);

	if (micadc_irq && !micadc_fiq)
	{
		set_state_unsynced(UNSP_IRQ1_LINE, ASSERT_LINE);
	}
	else
	{
		set_state_unsynced(UNSP_IRQ1_LINE, CLEAR_LINE);
	}

	if (m_ext_irq)
	{
		set_state_unsynced(UNSP_IRQ2_LINE, ASSERT_LINE);
	}
	else
	{
		set_state_unsynced(UNSP_IRQ2_LINE, CLEAR_LINE);
	}

	// the CHA/CHB FIFO empty interrupts are serviced on IRQ0 by default, but can
	// be promoted to the FIQ with the corresponding INT_Priority1 bits
	const bool cha_fifo_irq = m_gpl_chx->is_cha_fifo_empty_irq();
	const bool chb_fifo_irq = m_gpl_chx->is_chb_fifo_empty_irq();

	if ((cha_fifo_irq && !(m_int_priority_1 & 0x0010)) || (chb_fifo_irq && !(m_int_priority_1 & 0x0020)))
	{
		set_state_unsynced(UNSP_IRQ0_LINE, ASSERT_LINE);
	}
	else
	{
		set_state_unsynced(UNSP_IRQ0_LINE, CLEAR_LINE);
	}

	if ((cha_fifo_irq && (m_int_priority_1 & 0x0010)) || (chb_fifo_irq && (m_int_priority_1 & 0x0020)) || (rtc_irq && rtc_fiq) ||
		(timer_irqs & m_int_priority_3) || (micadc_irq && micadc_fiq))
	{
		set_state_unsynced(UNSP_FIQ_LINE, ASSERT_LINE);
	}
	else
	{
		set_state_unsynced(UNSP_FIQ_LINE, CLEAR_LINE);
	}

	halt_wake_check();
}

u16 generalplus_gpl951xx_device::read_space(offs_t offset)
{
	address_space &space = this->space(AS_PROGRAM);
	u16 val = space.read_word(offset);
	return val;
}

u16 generalplus_gpl951xx_device::flat_space_r(offs_t offset)
{
	// The SPU and the system DMA see the flash as one flat area starting at
	// 0x9000, like the CPU's directly mapped area with its seamless
	// continuation above 0x200000, but on their own buses, so they aren't
	// affected by the CPU's bank register and they reach past the end of the
	// CPU's address space (tamasmrt reads its save back from the end of its
	// 16MB flash by DMA from 0x807000). Addresses below the flash fall
	// through, so envelope data and DMA sources can be in RAM.
	if (offset >= 0x9000 && m_spiregion)
	{
		const offs_t flashword = offset - 0x9000;
		return (m_spiregion[((flashword * 2) + 0) & (m_spisize - 1)]) | (m_spiregion[((flashword * 2) + 1) & (m_spisize - 1)] << 8);
	}

	return read_space(offset);
}

void generalplus_gpl951xx_device::write_space(offs_t offset, u16 data)
{
	address_space &space = this->space(AS_PROGRAM);
	space.write_word(offset, data);
}

IRQ_CALLBACK_MEMBER(generalplus_gpl951xx_device::irq_vector_cb)
{
	if (irqline == UNSP_IRQ4_LINE)
		set_state_unsynced(UNSP_IRQ4_LINE, CLEAR_LINE);

	return 0;
}

void generalplus_gpl951xx_device::audioirq_w(int state)
{
	//set_state_unsynced(UNSP_IRQ5_LINE, state);
}

void generalplus_gpl951xx_device::videoirq_w(int state)
{
	set_state_unsynced(UNSP_IRQ5_LINE, state);
}

void generalplus_gpl951xx_device::device_add_mconfig(machine_config &config)
{
	SUNPLUS_GCM394_AUDIO(config, m_spg_audio, DERIVED_CLOCK(1, 1));
	m_spg_audio->write_irq_callback().set(FUNC(generalplus_gpl951xx_device::audioirq_w));
	m_spg_audio->space_read_callback().set(FUNC(generalplus_gpl951xx_device::flat_space_r));
	m_spg_audio->add_route(0, *this, 1.0, 0);
	m_spg_audio->add_route(1, *this, 1.0, 1);

	// technically I think this gets mixed down to the same 'DAC' as the regular audio output
	DAC_16BIT_R2R_TWOS_COMPLEMENT(config, m_dac0, 0).add_route(0, *this, 1.0, 0);
	DAC_16BIT_R2R_TWOS_COMPLEMENT(config, m_dac1, 0).add_route(0, *this, 1.0, 1);

	GPL_DMA(config, m_gpl_dma);
	m_gpl_dma->space_read_callback().set(FUNC(generalplus_gpl951xx_device::flat_space_r));
	m_gpl_dma->space_write_callback().set(FUNC(generalplus_gpl951xx_device::write_space));

	GPL_CHX(config, m_gpl_chx);
	m_gpl_chx->cha_write_callback().set(FUNC(generalplus_gpl951xx_device::dac_0_w));
	m_gpl_chx->chb_write_callback().set(FUNC(generalplus_gpl951xx_device::dac_1_w));
	m_gpl_chx->updateirqs_callback().set(FUNC(generalplus_gpl951xx_device::update_interrupts));

	GPL_TIMEBASE(config, m_gpl_timebase);
	m_gpl_timebase->updateirqs_callback().set(FUNC(generalplus_gpl951xx_device::update_interrupts));

	GCM394_VIDEO(config, m_spg_video, DERIVED_CLOCK(1, 1), DEVICE_SELF, m_screen);
	m_spg_video->write_video_irq_callback().set(FUNC(generalplus_gpl951xx_device::videoirq_w));
	m_spg_video->space_read_callback().set(FUNC(generalplus_gpl951xx_device::read_space));
	m_spg_video->set_video_space(DEVICE_SELF, AS_PROGRAM);
	// video data at 0x9000 and above is fetched from the flat SPI space so that
	// the fetches are not affected by the CPU's bank register, see flash_r
	m_spg_video->set_cs_video_space(DEVICE_SELF, AS_DATA, 0x9000);

	TIMER(config, m_timer[0]).configure_generic(FUNC(generalplus_gpl951xx_device::timer_cb<0>));
	TIMER(config, m_timer[1]).configure_generic(FUNC(generalplus_gpl951xx_device::timer_cb<1>));
	TIMER(config, m_timer[2]).configure_generic(FUNC(generalplus_gpl951xx_device::timer_cb<2>));
	TIMER(config, m_timer[3]).configure_generic(FUNC(generalplus_gpl951xx_device::timer_cb<3>));
	// timers e and f are a little different
	TIMER(config, m_timer[4]).configure_generic(FUNC(generalplus_gpl951xx_device::timer_cb<4>));
	TIMER(config, m_timer[5]).configure_generic(FUNC(generalplus_gpl951xx_device::timer_cb<5>));

	// timers g and h are for the cha/chb DAC (and can overflow trigger each other, not the above)
	TIMER(config, m_timer[6]).configure_generic(FUNC(generalplus_gpl951xx_device::timer_cb<6>));
	TIMER(config, m_timer[7]).configure_generic(FUNC(generalplus_gpl951xx_device::timer_cb<7>));

	TIMER(config, m_adc_timer).configure_generic(FUNC(generalplus_gpl951xx_device::adc_timer_cb));
	TIMER(config, m_cts_timer).configure_generic(FUNC(generalplus_gpl951xx_device::cts_timer_cb));
	TIMER(config, m_tft_timer).configure_generic(FUNC(generalplus_gpl951xx_device::tft_transfer_cb));

	GPL951XX_RTC(config, m_rtc);
	m_rtc->updateirqs_callback().set(FUNC(generalplus_gpl951xx_device::update_interrupts));
}

// it is not currently confirmed that this is the same for all GPL951xx chips, but it has been verified across multiple devices
ROM_START( gpl951xx )
	ROM_REGION16_BE( 0x2000, "internal", 0 )
	ROM_LOAD16_WORD_SWAP( "gpl951.bin", 0x00000, 0x2000, CRC(2872d489) SHA1(01752267b404d1bd3a61efa928223eb9e147faa3) )
ROM_END

const tiny_rom_entry *generalplus_gpl951xx_device::device_rom_region() const
{
	return ROM_NAME( gpl951xx );
}

DEFINE_DEVICE_TYPE(GPL951XX, generalplus_gpl951xx_device, "gpl951xx", "GeneralPlus GPL951xx")

generalplus_gpl951xx_device::generalplus_gpl951xx_device(const machine_config &mconfig, device_type type, const char *tag, device_t *owner, u32 clock, address_map_constructor internal) :
	unsp_20_device(mconfig, type, tag, owner, clock, internal),
	device_mixer_interface(mconfig, *this),
	m_flash_config("flash", ENDIANNESS_BIG, 16, 27, -1, address_map_constructor(FUNC(generalplus_gpl951xx_device::flash_map), this)),
	m_spi_out(*this),
	m_spi_out_cmd(*this),
	m_spi_reset(*this),
	m_pwrkey_in(*this, 0),
	m_i80_cmd_out(*this),
	m_i80_data_out(*this),
	m_port_in(*this, 0),
	m_port_out(*this),
	m_pwm_out(*this),
	m_adc_in(*this, 0),
	m_ldov50_in(*this, 0x5555),
	m_cts_in(*this, 0),
	m_mic_in(*this, 0),
	m_spi0_tx(*this),
	m_spi0_rx(*this, 0xff),
	m_i2c_scl_cb(*this),
	m_i2c_sda_cb(*this),
	m_i2c_sda_in_cb(*this, 1),
	m_timer(*this, { "timer_a", "timer_b", "timer_c", "timer_d", "timer_e", "timer_f", "timer_g", "timer_h" }),
	m_adc_timer(*this, "adc_timer"),
	m_cts_timer(*this, "cts_timer"),
	m_tft_timer(*this, "tft_timer"),
	m_rtc(*this, "rtc"),
	m_gpl_chx(*this, "gpl_chx"),
	m_dac0(*this, "dac0"),
	m_dac1(*this, "dac1"),
	m_gpl_dma(*this, "gpl_dma"),
	m_gpl_timebase(*this, "gpl_timebase"),
	m_screen(*this, finder_base::DUMMY_TAG),
	m_spg_video(*this, "spgvideo"),
	m_spg_audio(*this, "spgaudio"),
	m_mainram(*this, "mainram")
{
}

generalplus_gpl951xx_device::generalplus_gpl951xx_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock) :
	generalplus_gpl951xx_device(mconfig, GPL951XX, tag, owner, clock, address_map_constructor(FUNC(generalplus_gpl951xx_device::gpspi_direct_internal_map), this))
{
}

