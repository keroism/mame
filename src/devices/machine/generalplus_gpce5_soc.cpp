// license:BSD-3-Clause
// copyright-holders:keroism

/*
    GeneralPlus GPCE36xx / GPCE5xx series SoC

    u'nSP 2.0 core at up to 81.92MHz with 6K words of RAM (the upper 2K are
    the instruction cache when it is enabled), an 8 channel ADPCM SPU, two
    channel audio PWM and the usual timers, SPI, UART, DMA and touch key
    peripherals. There's no program ROM inside; the program runs from a serial
    flash on SPI1.

    The registers are documented in the GPCE36_CE5.h header that comes with
    GeneralPlus' u'nSP IDE. They have little in common with the GPL951xx, and
    the ADC, audio, DMA and flash window are different from the GPCE4 too.

    Memory map (word addresses)

    000000-0017ff  RAM
    002800-00287f  SPU channels
    003000-0030ff  peripherals
    008000-2fffff  flash, starting from its first word
    300000-3fffff  1M word window on the flash selected by P_SPI_Bank

    The internal boot ROM isn't dumped. It loads a block that sets up the
    flash interface into RAM and runs it from there; what the header of the
    flash image says about the block is enough to do the same here:

    00  "CE5X"
    28  source address (2 words)
    2a  destination address
    2b  length in words

    The block starts with the CPU vector table. Interrupts take their vectors
    from a copy of it at the start of the RAM. A real unit crashes on the first
    interrupt if that is overwritten, and programs leave the 16 words alone but
    use the RAM right after them. They don't write the table themselves, so it
    has to be the boot ROM that does.

    TODO:
    - SPU (the programs of the known users mix their sound in software)
    - UART, capture and IR
    - the touch block's timers for other uses than touch key sensing
    - DMA requests other than SPI2 and memory to memory
    - watchdog
    - time it takes to read the flash, and the instruction cache
*/

#include "emu.h"
#include "generalplus_gpce5_soc.h"

#include <algorithm>

#define LOG_IO      (1U << 1)
#define LOG_TIMERS  (1U << 2)
#define LOG_SYSTEM  (1U << 3)
#define LOG_IRQ     (1U << 4)
#define LOG_SPI     (1U << 5)
#define LOG_DMA     (1U << 6)
#define LOG_ADC     (1U << 7)
#define LOG_AUDIO   (1U << 8)
#define LOG_UART    (1U << 9)
#define LOG_OTHER   (1U << 10)

#define VERBOSE     (0)

#include "logmacro.h"

DEFINE_DEVICE_TYPE(GPCE5, generalplus_gpce5_device, "gpce5", "GeneralPlus GPCE5 series SoC")

namespace {

constexpr offs_t FLASH_BASE = 0x8000;
constexpr offs_t FLASH_WINDOW = 0x300000;

// size of the CPU vector table
constexpr u16 VECTORS = 16;

// end of the RAM that isn't shared with the cache
constexpr u16 BOOT_STACK = 0x0fff;

// P_INT_Ctrl, P_INT_Status and P_FIQ_Sel
constexpr u16 INT_TIMER_A = 0x8000; // B and C follow it
constexpr u16 INT_DMA1    = 0x1000;
constexpr u16 INT_ADC     = 0x0800;
constexpr u16 INT_DMA2    = 0x0200;
constexpr u16 INT_KEY     = 0x0010;
constexpr u16 INT_EXT1    = 0x0002;
constexpr u16 INT_EXT2    = 0x0001;

// P_INT2_Ctrl, P_INT2_Status and P_FIQ_Sel2
constexpr u16 INT2_TOUCH_A = 0x1000;
constexpr u16 INT2_TOUCH_B = 0x0800;

// the sources behind each interrupt line
constexpr u16 IRQ_SOURCES[8][2] =
{
	{ 0x8000, 0x0000 }, // timer A
	{ 0x4000, 0x0000 }, // timer B
	{ 0x2000, 0x0000 }, // timer C
	{ 0x1f80, 0x0000 }, // DMA1, ADC, illegal access, DMA2, SPI2, SPI1
	{ 0x0010, 0x0000 }, // key change
	{ 0x0007, 0x0000 }, // SPU, EXT1, EXT2
	{ 0x0000, 0x1f00 }, // touch timers, 4096Hz, 2048Hz, 512Hz
	{ 0x0000, 0x003f }  // stack, CPU RX, UART, 64Hz, 16Hz, 2Hz
};

// pins of port B that are also external interrupts
constexpr unsigned EXT2_PIN = 10;
constexpr unsigned EXT1_PIN = 11;

// pin of port C that is also the SPI1 chip select
constexpr unsigned SPI1_CS_PIN = 5;

// P_SPI_Ctrl
constexpr unsigned SPI_CTRL_AUTO = 14;
constexpr unsigned SPI_CTRL_CS   = 12;
constexpr u16 SPI_CTRL_RESET     = 0x0800;

// P_SPI_Man_Ctrl
constexpr unsigned SPI_MAN_TX_DMA = 5;
constexpr unsigned SPI_MAN_CS     = 1;

// P_CMPADC_Ctrl0, P_CMPADC_Ctrl1 and P_CMPADC_Status
constexpr unsigned ADC_DISCHARGE = 7;
constexpr u16 ADC_STATUS_FLAGS   = 0x00c0;
constexpr u16 ADC_STATUS_DONE    = 0x0080;

// internal reference on ADC channel 7
constexpr u16 ADC_V12_MILLIVOLTS = 1162;

// requests selected by P_DMAx_CTRL0
constexpr unsigned DMA_REQUEST_SPI2 = 3;
constexpr unsigned DMA_REQUEST_MEM  = 7;

// P_PWMx_Ctrl
constexpr unsigned PWM_ENABLE = 14;

// P_CTS_Ctrl0 and P_CTS_Ctrl1
constexpr unsigned TOUCH_ENABLE = 0;
constexpr unsigned TOUCH_START  = 0;

// Rates of the touch oscillator with a pad connected. They depend on the
// capacitance of the pad, a finger adds to it and slows the oscillator down.
constexpr u32 TOUCH_RATE_IDLE    = 1'000'000;
constexpr u32 TOUCH_RATE_TOUCHED =   900'000;

} // anonymous namespace


generalplus_gpce5_device::generalplus_gpce5_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: unsp_20_device(mconfig, GPCE5, tag, owner, clock, address_map_constructor(FUNC(generalplus_gpce5_device::internal_map), this))
	, device_mixer_interface(mconfig, *this)
	, m_ram(*this, "ram")
	, m_spirom(*this, finder_base::DUMMY_TAG)
	, m_dac(*this, "dac%u", 1U)
	, m_port_out(*this)
	, m_spi1_cs_cb(*this)
	, m_spi1_tx(*this)
	, m_spi1_rx(*this, 0xff)
	, m_spi2_tx(*this)
	, m_spi2_rx(*this, 0xff)
	, m_adc_in(*this, 0)
	, m_pwm_out(*this)
{
}

void generalplus_gpce5_device::internal_map(address_map &map)
{
	map(0x000000, 0x0017ff).ram().share(m_ram);

	map(0x003000, 0x0030ff).rw(FUNC(generalplus_gpce5_device::other_r), FUNC(generalplus_gpce5_device::other_w));

	map(0x003000, 0x00300b).rw(FUNC(generalplus_gpce5_device::port_reg_r), FUNC(generalplus_gpce5_device::port_reg_w));
	map(0x00300c, 0x00300e).rw(FUNC(generalplus_gpce5_device::wakeup_mask_r), FUNC(generalplus_gpce5_device::wakeup_mask_w));
	map(0x00300f, 0x00300f).rw(FUNC(generalplus_gpce5_device::io_ctrl_r), FUNC(generalplus_gpce5_device::io_ctrl_w));

	map(0x003010, 0x003015).rw(FUNC(generalplus_gpce5_device::timer_r), FUNC(generalplus_gpce5_device::timer_w));
	map(0x003016, 0x003016).rw(FUNC(generalplus_gpce5_device::timer_ctrl_r), FUNC(generalplus_gpce5_device::timer_ctrl_w));

	map(0x003020, 0x003028).rw(FUNC(generalplus_gpce5_device::pwm_ctrl_r), FUNC(generalplus_gpce5_device::pwm_ctrl_w));

	map(0x003030, 0x003030).rw(FUNC(generalplus_gpce5_device::system_clock_r), FUNC(generalplus_gpce5_device::system_clock_w));
	map(0x003031, 0x003031).w(FUNC(generalplus_gpce5_device::system_reset_w));
	map(0x003032, 0x003032).rw(FUNC(generalplus_gpce5_device::reset_lvd_ctrl_r), FUNC(generalplus_gpce5_device::reset_lvd_ctrl_w));
	map(0x003033, 0x003033).w(FUNC(generalplus_gpce5_device::timebase_clear_w));
	map(0x003034, 0x003034).w(FUNC(generalplus_gpce5_device::watchdog_clear_w));
	map(0x003036, 0x003036).w(FUNC(generalplus_gpce5_device::system_sleep_w));
	map(0x003039, 0x003039).rw(FUNC(generalplus_gpce5_device::cache_ctrl_r), FUNC(generalplus_gpce5_device::cache_ctrl_w));

	map(0x003040, 0x003040).rw(FUNC(generalplus_gpce5_device::audio_ctrl_r<2>), FUNC(generalplus_gpce5_device::audio_ctrl_w<2>));
	map(0x003041, 0x003041).rw(FUNC(generalplus_gpce5_device::audio_data_r<0>), FUNC(generalplus_gpce5_device::audio_data_w<0>));
	map(0x003042, 0x003042).rw(FUNC(generalplus_gpce5_device::audio_data_r<1>), FUNC(generalplus_gpce5_device::audio_data_w<1>));
	map(0x003043, 0x003043).rw(FUNC(generalplus_gpce5_device::audio_ctrl_r<1>), FUNC(generalplus_gpce5_device::audio_ctrl_w<1>));
	map(0x003044, 0x003044).rw(FUNC(generalplus_gpce5_device::audio_ctrl_r<3>), FUNC(generalplus_gpce5_device::audio_ctrl_w<3>));
	map(0x003045, 0x003045).rw(FUNC(generalplus_gpce5_device::audio_ctrl_r<4>), FUNC(generalplus_gpce5_device::audio_ctrl_w<4>));

	map(0x003050, 0x003050).rw(FUNC(generalplus_gpce5_device::int_ctrl_r<0>), FUNC(generalplus_gpce5_device::int_ctrl_w<0>));
	map(0x003051, 0x003051).rw(FUNC(generalplus_gpce5_device::int_status_r<0>), FUNC(generalplus_gpce5_device::int_status_w<0>));
	map(0x003052, 0x003052).rw(FUNC(generalplus_gpce5_device::fiq_sel_r<0>), FUNC(generalplus_gpce5_device::fiq_sel_w<0>));
	map(0x003053, 0x003053).rw(FUNC(generalplus_gpce5_device::int_ctrl_r<1>), FUNC(generalplus_gpce5_device::int_ctrl_w<1>));
	map(0x003054, 0x003054).rw(FUNC(generalplus_gpce5_device::int_status_r<1>), FUNC(generalplus_gpce5_device::int_status_w<1>));
	map(0x003055, 0x003055).rw(FUNC(generalplus_gpce5_device::fiq_sel_r<1>), FUNC(generalplus_gpce5_device::fiq_sel_w<1>));

	map(0x003070, 0x003070).rw(FUNC(generalplus_gpce5_device::adc_ctrl0_r), FUNC(generalplus_gpce5_device::adc_ctrl0_w));
	map(0x003071, 0x003071).rw(FUNC(generalplus_gpce5_device::adc_ctrl1_r), FUNC(generalplus_gpce5_device::adc_ctrl1_w));
	map(0x003072, 0x003072).rw(FUNC(generalplus_gpce5_device::adc_status_r), FUNC(generalplus_gpce5_device::adc_status_w));
	map(0x003073, 0x003073).r(FUNC(generalplus_gpce5_device::adc_data_r));

	map(0x003090, 0x003090).rw(FUNC(generalplus_gpce5_device::spi_ctrl_r<1>), FUNC(generalplus_gpce5_device::spi_ctrl_w<1>));
	map(0x003091, 0x003091).rw(FUNC(generalplus_gpce5_device::spi_tx_status_r<1>), FUNC(generalplus_gpce5_device::spi_tx_status_w<1>));
	map(0x003092, 0x003092).w(FUNC(generalplus_gpce5_device::spi_tx_data_w<1>));
	map(0x003093, 0x003093).rw(FUNC(generalplus_gpce5_device::spi_rx_status_r<1>), FUNC(generalplus_gpce5_device::spi_rx_status_w<1>));
	map(0x003094, 0x003094).r(FUNC(generalplus_gpce5_device::spi_rx_data_r<1>));
	map(0x003095, 0x003095).rw(FUNC(generalplus_gpce5_device::spi_misc_r<1>), FUNC(generalplus_gpce5_device::spi_misc_w<1>));
	map(0x003096, 0x003096).rw(FUNC(generalplus_gpce5_device::spi_man_ctrl_r<1>), FUNC(generalplus_gpce5_device::spi_man_ctrl_w<1>));

	map(0x0030a0, 0x0030a0).rw(FUNC(generalplus_gpce5_device::dma_intsts_r), FUNC(generalplus_gpce5_device::dma_intsts_w));
	map(0x0030a1, 0x0030a6).rw(FUNC(generalplus_gpce5_device::dma_r<0>), FUNC(generalplus_gpce5_device::dma_w<0>));
	map(0x0030b1, 0x0030b6).rw(FUNC(generalplus_gpce5_device::dma_r<1>), FUNC(generalplus_gpce5_device::dma_w<1>));

	map(0x0030c0, 0x0030c0).w(FUNC(generalplus_gpce5_device::uart_data_w));
	map(0x0030c4, 0x0030c4).r(FUNC(generalplus_gpce5_device::uart_status_r));

	map(0x0030d0, 0x0030d1).rw(FUNC(generalplus_gpce5_device::touch_ctrl_r), FUNC(generalplus_gpce5_device::touch_ctrl_w));
	map(0x0030d2, 0x0030d5).rw(FUNC(generalplus_gpce5_device::touch_timer_r), FUNC(generalplus_gpce5_device::touch_timer_w));
	map(0x0030d6, 0x0030d6).r(FUNC(generalplus_gpce5_device::touch_capture_r));

	map(0x0030e0, 0x0030e0).rw(FUNC(generalplus_gpce5_device::spi_ctrl_r<0>), FUNC(generalplus_gpce5_device::spi_ctrl_w<0>));
	map(0x0030e1, 0x0030e1).rw(FUNC(generalplus_gpce5_device::spi_tx_status_r<0>), FUNC(generalplus_gpce5_device::spi_tx_status_w<0>));
	map(0x0030e2, 0x0030e2).w(FUNC(generalplus_gpce5_device::spi_tx_data_w<0>));
	map(0x0030e3, 0x0030e3).rw(FUNC(generalplus_gpce5_device::spi_rx_status_r<0>), FUNC(generalplus_gpce5_device::spi_rx_status_w<0>));
	map(0x0030e4, 0x0030e4).r(FUNC(generalplus_gpce5_device::spi_rx_data_r<0>));
	map(0x0030e5, 0x0030e5).rw(FUNC(generalplus_gpce5_device::spi_misc_r<0>), FUNC(generalplus_gpce5_device::spi_misc_w<0>));
	map(0x0030e6, 0x0030e6).rw(FUNC(generalplus_gpce5_device::spi_man_ctrl_r<0>), FUNC(generalplus_gpce5_device::spi_man_ctrl_w<0>));
	map(0x0030e9, 0x0030e9).rw(FUNC(generalplus_gpce5_device::spi_bank_r), FUNC(generalplus_gpce5_device::spi_bank_w));

	// the flash from 008000 is installed when starting
	map(0x300000, 0x3fffff).r(FUNC(generalplus_gpce5_device::flash_window_r));
}

void generalplus_gpce5_device::device_add_mconfig(machine_config &config)
{
	// both channels drive the same push-pull speaker output
	DAC_16BIT_R2R_TWOS_COMPLEMENT(config, m_dac[0], 0).add_route(0, *this, 0.5, 0);
	DAC_16BIT_R2R_TWOS_COMPLEMENT(config, m_dac[1], 0).add_route(0, *this, 0.5, 0);
}

void generalplus_gpce5_device::device_start()
{
	unsp_20_device::device_start();

	offs_t const direct = std::min<offs_t>(m_spirom.length(), FLASH_WINDOW - FLASH_BASE);
	space(AS_PROGRAM).install_rom(FLASH_BASE, FLASH_BASE + direct - 1, m_spirom.target());

	for (emu_timer *&timer : m_overflow_timer)
		timer = timer_alloc(FUNC(generalplus_gpce5_device::timer_overflow), this);
	m_timebase_timer = timer_alloc(FUNC(generalplus_gpce5_device::timebase_tick), this);
	m_adc_timer = timer_alloc(FUNC(generalplus_gpce5_device::adc_done), this);
	for (emu_timer *&timer : m_dma_timer)
		timer = timer_alloc(FUNC(generalplus_gpce5_device::dma_done), this);
	m_touch_timer = timer_alloc(FUNC(generalplus_gpce5_device::touch_done), this);

	for (gpio_port &port : m_port)
		port = gpio_port{};
	std::fill(std::begin(m_touch_pads), std::end(m_touch_pads), 0);
	m_software_reset = false;

	save_item(STRUCT_MEMBER(m_port, buffer));
	save_item(STRUCT_MEMBER(m_port, direction));
	save_item(STRUCT_MEMBER(m_port, attribute));
	save_item(STRUCT_MEMBER(m_port, wakeup_mask));
	save_item(STRUCT_MEMBER(m_port, pins));
	save_item(STRUCT_MEMBER(m_port, output));
	save_item(STRUCT_MEMBER(m_port, output_mask));
	save_item(STRUCT_MEMBER(m_timer, data));
	save_item(STRUCT_MEMBER(m_timer, count));
	for (unsigned i = 0; i < TIMERS; i++)
		save_item(NAME(m_timer[i].base), i);
	save_item(STRUCT_MEMBER(m_dma, ctrl0));
	save_item(STRUCT_MEMBER(m_dma, ctrl1));
	save_item(STRUCT_MEMBER(m_dma, count));
	save_item(STRUCT_MEMBER(m_dma, source));
	save_item(STRUCT_MEMBER(m_dma, dest));
	save_item(STRUCT_MEMBER(m_dma, busy));
	save_item(STRUCT_MEMBER(m_spi, ctrl));
	save_item(STRUCT_MEMBER(m_spi, tx_status));
	save_item(STRUCT_MEMBER(m_spi, rx_status));
	save_item(STRUCT_MEMBER(m_spi, misc));
	save_item(STRUCT_MEMBER(m_spi, man_ctrl));
	save_item(STRUCT_MEMBER(m_spi, rx_fifo));
	save_item(STRUCT_MEMBER(m_spi, rx_count));
	for (unsigned i = 0; i < std::size(m_spi); i++)
		save_item(NAME(m_spi[i].tx_end), i);
	save_item(NAME(m_other_regs));
	save_item(NAME(m_io_ctrl));
	save_item(NAME(m_timer_ctrl));
	save_item(NAME(m_pwm_ctrl));
	save_item(NAME(m_system_clock));
	save_item(NAME(m_reset_lvd_ctrl));
	save_item(NAME(m_cache_ctrl));
	save_item(NAME(m_audio_ctrl));
	save_item(NAME(m_audio_data));
	save_item(NAME(m_int_ctrl));
	save_item(NAME(m_int_status));
	save_item(NAME(m_fiq_sel));
	save_item(NAME(m_adc_ctrl0));
	save_item(NAME(m_adc_ctrl1));
	save_item(NAME(m_adc_status));
	save_item(NAME(m_adc_data));
	save_item(NAME(m_spi_bank));
	save_item(NAME(m_dma_intsts));
	save_item(NAME(m_touch_pads));
	save_item(NAME(m_touch_ctrl));
	save_item(NAME(m_touch_data));
	save_item(NAME(m_touch_count));
	save_item(NAME(m_touch_capture));
	save_item(NAME(m_timebase));
	save_item(NAME(m_spi1_cs));
	save_item(NAME(m_software_reset));
	save_item(NAME(m_sleeping));
}

void generalplus_gpce5_device::device_reset()
{
	// has to be in place before the CPU core fetches the reset vector
	load_boot_block();

	unsp_20_device::device_reset();

	// the block makes calls before the program sets up its stack
	set_state_int(UNSP_SP, BOOT_STACK);

	for (gpio_port &port : m_port)
	{
		port.buffer = 0;
		port.direction = 0;
		port.attribute = 0;
		port.wakeup_mask = 0xffff;
	}
	std::fill(std::begin(m_timer), std::end(m_timer), timer_channel{});
	std::fill(std::begin(m_dma), std::end(m_dma), dma_channel{});
	std::fill(std::begin(m_spi), std::end(m_spi), spi_port{});
	std::fill(std::begin(m_other_regs), std::end(m_other_regs), 0);
	m_io_ctrl = 0;
	m_timer_ctrl = 0;
	m_reset_lvd_ctrl = m_software_reset ? 0x4000 : 0x0000;
	m_software_reset = false;
	m_cache_ctrl = 0;
	std::fill(std::begin(m_audio_ctrl), std::end(m_audio_ctrl), 0);
	std::fill(std::begin(m_audio_data), std::end(m_audio_data), 0);
	std::fill(std::begin(m_int_ctrl), std::end(m_int_ctrl), 0);
	std::fill(std::begin(m_int_status), std::end(m_int_status), 0);
	std::fill(std::begin(m_fiq_sel), std::end(m_fiq_sel), 0);
	m_adc_ctrl0 = 0;
	m_adc_ctrl1 = 0;
	m_adc_status = 0;
	m_adc_data = 0;
	m_spi_bank = 0;
	m_dma_intsts = 0;
	std::fill(std::begin(m_touch_ctrl), std::end(m_touch_ctrl), 0);
	std::fill(std::begin(m_touch_data), std::end(m_touch_data), 0);
	std::fill(std::begin(m_touch_count), std::end(m_touch_count), 0);
	m_touch_capture = 0;
	m_timebase = 0;
	m_spi1_cs = 1;

	if (m_sleeping)
	{
		m_sleeping = false;
		resume(SUSPEND_REASON_HALT);
	}

	for (emu_timer *timer : m_overflow_timer)
		timer->adjust(attotime::never);
	for (emu_timer *timer : m_dma_timer)
		timer->adjust(attotime::never);
	m_adc_timer->adjust(attotime::never);
	m_touch_timer->adjust(attotime::never);
	m_timebase_timer->adjust(attotime::from_hz(4096), 0, attotime::from_hz(4096));

	// the slowest clock is the default
	system_clock_w(0x00e0);

	update_interrupts();
	for (unsigned port = 0; port < PORTS; port++)
		update_port(port);
	m_spi1_cs_cb(m_spi1_cs);
	for (unsigned channel = 0; channel < PWM_CHANNELS; channel++)
		pwm_ctrl_w(channel, 0);
	update_dac(0);
	update_dac(1);
}

// what the internal boot ROM is known to do
void generalplus_gpce5_device::load_boot_block()
{
	u32 const source = m_spirom[0x28] | (u32(m_spirom[0x29]) << 16);
	u16 const dest = m_spirom[0x2a];
	u16 const length = m_spirom[0x2b];

	bool const valid = (m_spirom[0x00] == 0x3558) && (m_spirom[0x01] == 0x4345) && // "CE5X"
			(source >= FLASH_BASE) && ((source - FLASH_BASE + length) <= m_spirom.length()) &&
			(length >= VECTORS) && ((dest + length) <= m_ram.length());
	if (valid)
	{
		std::copy_n(&m_spirom[source - FLASH_BASE], length, &m_ram[dest]);
		std::copy_n(&m_spirom[source - FLASH_BASE], VECTORS, &m_ram[0]);
	}
	else
	{
		logerror("no valid boot block in the flash\n");
	}

	set_vectorbase(0);
	set_bootvectorbase(0);
}

u16 generalplus_gpce5_device::flash_window_r(offs_t offset)
{
	// the bank selects the upper bits of the same address space the directly
	// mapped part is in, so the flash is offset by the same amount
	offs_t const address = (offs_t(m_spi_bank) << 20) | offset;
	if (address < FLASH_BASE)
		return 0;

	return m_spirom[(address - FLASH_BASE) % m_spirom.length()];
}

// Settings that make no difference here, like the timing of the flash
// interface, and those of the parts that aren't emulated. Programs change
// single fields and rely on reading the rest back.
u16 generalplus_gpce5_device::other_r(offs_t offset)
{
	if (!machine().side_effects_disabled())
		LOGMASKED(LOG_OTHER, "%s: read from unhandled register %04x\n", machine().describe_context(), offset + 0x3000);
	return m_other_regs[offset];
}

void generalplus_gpce5_device::other_w(offs_t offset, u16 data)
{
	LOGMASKED(LOG_OTHER, "%s: write to unhandled register %04x = %04x\n", machine().describe_context(), offset + 0x3000, data);
	m_other_regs[offset] = data;
}


// GPIO
//
// Direction  Attribute  Buffer
//     0          0         0    input with pull-down
//     0          0         1    input with pull-up (IOB0-7), floating (others)
//     0          1         x    floating input
//     1          0         x    output, inverted
//     1          1         x    output
//
// The pulls aren't emulated, input pins always read as the level set for them.

u16 generalplus_gpce5_device::port_reg_r(offs_t offset)
{
	gpio_port const &port = m_port[offset >> 2];
	switch (offset & 3)
	{
	default:
	case 0: return port.output | (port.pins & ~port.direction);
	case 1: return port.buffer;
	case 2: return port.direction;
	case 3: return port.attribute;
	}
}

void generalplus_gpce5_device::port_reg_w(offs_t offset, u16 data)
{
	gpio_port &port = m_port[offset >> 2];
	switch (offset & 3)
	{
	case 0: return; // read only
	case 1: port.buffer = data; break;
	case 2: port.direction = data; break;
	case 3: port.attribute = data; break;
	}
	update_port(offset >> 2);
}

void generalplus_gpce5_device::update_port(unsigned which)
{
	gpio_port &port = m_port[which];
	u16 const output = (port.buffer ^ ~port.attribute) & port.direction;
	if ((output == port.output) && (port.direction == port.output_mask))
		return;

	LOGMASKED(LOG_IO, "%s: port %c output %04x mask %04x\n", machine().describe_context(), 'A' + which, output, port.direction);
	port.output = output;
	port.output_mask = port.direction;
	m_port_out[which](0, output, port.direction);
	if (which == 2)
		update_spi1_cs();
}

void generalplus_gpce5_device::set_pin(unsigned which, unsigned bit, int state)
{
	gpio_port &port = m_port[which];
	if (BIT(port.pins, bit) == (state ? 1 : 0))
		return;

	port.pins ^= u16(1) << bit;
	if (BIT(port.direction, bit))
		return;

	if (!BIT(port.wakeup_mask, bit))
		raise_interrupt(0, INT_KEY);

	// bits 4 and 2 of P_IO_Ctrl select the falling edge
	if ((which == 1) && (bit == EXT2_PIN) && (BIT(port.pins, bit) != BIT(m_io_ctrl, 4)))
		raise_interrupt(0, INT_EXT2);
	if ((which == 1) && (bit == EXT1_PIN) && (BIT(port.pins, bit) != BIT(m_io_ctrl, 2)))
		raise_interrupt(0, INT_EXT1);
}

// pins with their bit set can't wake the system
u16 generalplus_gpce5_device::wakeup_mask_r(offs_t offset)
{
	return m_port[offset].wakeup_mask;
}

void generalplus_gpce5_device::wakeup_mask_w(offs_t offset, u16 data)
{
	LOGMASKED(LOG_IO, "%s: port %c wakeup mask %04x\n", machine().describe_context(), char('A' + offset), data);
	m_port[offset].wakeup_mask = data;
}

u16 generalplus_gpce5_device::io_ctrl_r()
{
	return m_io_ctrl;
}

void generalplus_gpce5_device::io_ctrl_w(u16 data)
{
	LOGMASKED(LOG_IO, "%s: io_ctrl_w %04x\n", machine().describe_context(), data);
	m_io_ctrl = data;
}


// Interrupts

void generalplus_gpce5_device::raise_interrupt(unsigned which, u16 mask)
{
	m_int_status[which] |= mask;
	update_interrupts();

	if (m_sleeping && ((m_int_status[0] & (m_int_ctrl[0] | INT_KEY)) || (m_int_status[1] & m_int_ctrl[1])))
	{
		LOGMASKED(LOG_SYSTEM, "waking up, status %04x %04x\n", m_int_status[0], m_int_status[1]);
		m_sleeping = false;
		resume(SUSPEND_REASON_HALT);
		timers_run();
	}
}

void generalplus_gpce5_device::update_interrupts()
{
	u16 const active[2] = { u16(m_int_status[0] & m_int_ctrl[0]), u16(m_int_status[1] & m_int_ctrl[1]) };

	set_state_unsynced(UNSP_FIQ_LINE, ((active[0] & m_fiq_sel[0]) || (active[1] & m_fiq_sel[1])) ? ASSERT_LINE : CLEAR_LINE);
	for (unsigned i = 0; i < std::size(IRQ_SOURCES); i++)
	{
		bool const state = (active[0] & ~m_fiq_sel[0] & IRQ_SOURCES[i][0]) || (active[1] & ~m_fiq_sel[1] & IRQ_SOURCES[i][1]);
		set_state_unsynced(UNSP_IRQ0_LINE + i, state ? ASSERT_LINE : CLEAR_LINE);
	}
}

template <unsigned Which>
u16 generalplus_gpce5_device::int_ctrl_r()
{
	return m_int_ctrl[Which];
}

template <unsigned Which>
void generalplus_gpce5_device::int_ctrl_w(u16 data)
{
	if (m_int_ctrl[Which] != data)
		LOGMASKED(LOG_IRQ, "%s: int_ctrl_w<%u> %04x\n", machine().describe_context(), Which, data);
	m_int_ctrl[Which] = data;
	update_interrupts();
}

template <unsigned Which>
u16 generalplus_gpce5_device::int_status_r()
{
	return m_int_status[Which];
}

template <unsigned Which>
void generalplus_gpce5_device::int_status_w(u16 data)
{
	m_int_status[Which] &= ~data;
	update_interrupts();
}

template <unsigned Which>
u16 generalplus_gpce5_device::fiq_sel_r()
{
	return m_fiq_sel[Which];
}

template <unsigned Which>
void generalplus_gpce5_device::fiq_sel_w(u16 data)
{
	LOGMASKED(LOG_IRQ, "%s: fiq_sel_w<%u> %04x\n", machine().describe_context(), Which, data);
	m_fiq_sel[Which] = data;
	update_interrupts();
}


// Timers

// Timers A and B only count 14 bits. They load the value of their data register
// divided by four, with the two upper bits set. On a real unit timer A reads
// fb00 with ec00 in its data register, and timer B c000 with 0. With clocks 14
// and 15 timer B then goes up at 1/64 and 1/128 of the system clock, as the
// header has them, and wraps from ffff to c000. Timer C has all 16 bits.
//
// What is kept here are the 16 bits of the data register, which count four times
// as fast, so 1/16 and 1/32 for those two. The display of bitzeehp shows that it
// takes that long to overflow: the longest delay it uses for a line, 64036, has
// to last 25ms, and all lines of a picture have to fit into a swing of 25ms.

u32 generalplus_gpce5_device::timer_clock(unsigned which) const
{
	unsigned const source = BIT(m_timer_ctrl, which * 4, 4);
	if ((which == 1) && (source >= 14))
		return clock() >> (source - 10);
	if (source >= 8)
		return clock() >> (source - 8);
	if (source == 3)
		return 32'768;
	return 0; // software count, external and audio clocks aren't supported
}

u16 generalplus_gpce5_device::timer_count(unsigned which) const
{
	timer_channel const &timer = m_timer[which];
	u32 const rate = m_sleeping ? 0 : timer_clock(which);
	if (!rate)
		return timer.count;

	return std::min<u64>(timer.count + (machine().time() - timer.base).as_ticks(rate), 0xffff);
}

void generalplus_gpce5_device::timer_run(unsigned which, u16 count)
{
	timer_channel &timer = m_timer[which];
	timer.count = count;
	timer.base = machine().time();

	u32 const rate = timer_clock(which);
	m_overflow_timer[which]->adjust(rate ? attotime::from_ticks(0x10000 - count, rate) : attotime::never, which);
}

void generalplus_gpce5_device::timers_hold()
{
	for (unsigned i = 0; i < TIMERS; i++)
	{
		m_timer[i].count = timer_count(i);
		m_timer[i].base = machine().time();
		m_overflow_timer[i]->adjust(attotime::never);
	}
}

void generalplus_gpce5_device::timers_run()
{
	for (unsigned i = 0; i < TIMERS; i++)
		timer_run(i, m_timer[i].count);
}

TIMER_CALLBACK_MEMBER(generalplus_gpce5_device::timer_overflow)
{
	timer_run(param, m_timer[param].data);

	// the audio channels take their next sample from the timer selected
	for (unsigned channel = 0; channel < 2; channel++)
	{
		if (BIT(m_audio_ctrl[1], channel * 8, 2) == (param + 1))
			update_dac(channel);
	}

	raise_interrupt(0, INT_TIMER_A >> param);
}

u16 generalplus_gpce5_device::timer_r(offs_t offset)
{
	unsigned const which = offset >> 1;
	if (!BIT(offset, 0))
		return m_timer[which].data;

	u16 const count = timer_count(which);
	return (which == 2) ? count : (0xc000 | (count >> 2));
}

void generalplus_gpce5_device::timer_w(offs_t offset, u16 data)
{
	unsigned const which = offset >> 1;
	if (BIT(offset, 0))
	{
		// loads the data register, no matter what is written
		timer_run(which, m_timer[which].data);
	}
	else
	{
		LOGMASKED(LOG_TIMERS, "%s: timer %c data %04x\n", machine().describe_context(), 'A' + which, data);
		m_timer[which].data = data;
	}
}

u16 generalplus_gpce5_device::timer_ctrl_r()
{
	return m_timer_ctrl;
}

void generalplus_gpce5_device::timer_ctrl_w(u16 data)
{
	LOGMASKED(LOG_TIMERS, "%s: timer_ctrl_w %04x\n", machine().describe_context(), data);
	timers_hold();
	m_timer_ctrl = data;
	timers_run();
}

TIMER_CALLBACK_MEMBER(generalplus_gpce5_device::timebase_tick)
{
	u16 const old = m_timebase++;
	u16 const falling = old & ~m_timebase;

	u16 status = 0x0400;                  // 4096Hz
	if (BIT(falling, 0)) status |= 0x0200; // 2048Hz
	if (BIT(falling, 2)) status |= 0x0100; // 512Hz
	if (BIT(falling, 5)) status |= 0x0004; // 64Hz
	if (BIT(falling, 7)) status |= 0x0002; // 16Hz
	if (BIT(falling, 10)) status |= 0x0001; // 2Hz
	raise_interrupt(1, status);
}

void generalplus_gpce5_device::timebase_clear_w(u16 data)
{
	m_timebase = 0;
	m_timebase_timer->adjust(attotime::from_hz(4096), 0, attotime::from_hz(4096));
}


// PWM outputs
//
// Only the duty is reported, there's no use for the clock selected so far.

u16 generalplus_gpce5_device::pwm_ctrl_r(offs_t offset)
{
	return m_pwm_ctrl[offset];
}

void generalplus_gpce5_device::pwm_ctrl_w(offs_t offset, u16 data)
{
	// the bit that clears the counter isn't kept
	m_pwm_ctrl[offset] = data & 0x7fff;

	// anything over 256 is a square wave
	u16 const duty = BIT(data, 0, 9);
	m_pwm_out[offset](BIT(data, PWM_ENABLE) ? ((duty > 256) ? 128 : duty) : 0);
}


// System control

u16 generalplus_gpce5_device::system_clock_r()
{
	// oscillator calibrations are ready at once and always pass
	u16 data = m_system_clock & 0x0cf4;
	if (BIT(m_system_clock, 10))
		data |= 0x0300;
	if (BIT(m_system_clock, 2))
		data |= 0x0003;
	return data;
}

void generalplus_gpce5_device::system_clock_w(u16 data)
{
	static constexpr u8 DIVIDERS[8] = { 1, 2, 3, 4, 6, 8, 12, 16 };

	LOGMASKED(LOG_SYSTEM, "%s: system_clock_w %04x\n", machine().describe_context(), data);
	timers_hold();
	m_system_clock = data;
	set_clock_scale(1.0 / DIVIDERS[BIT(data, 5, 3)]);
	timers_run();
}

void generalplus_gpce5_device::system_reset_w(u16 data)
{
	LOGMASKED(LOG_SYSTEM, "%s: system_reset_w %04x\n", machine().describe_context(), data);
	if (data == 0x5555)
		machine().scheduler().synchronize(timer_expired_delegate(FUNC(generalplus_gpce5_device::software_reset), this));
}

TIMER_CALLBACK_MEMBER(generalplus_gpce5_device::software_reset)
{
	m_software_reset = true;
	reset();
}

// the upper bits are flags for the cause of the reset and for low voltage
u16 generalplus_gpce5_device::reset_lvd_ctrl_r()
{
	return m_reset_lvd_ctrl;
}

void generalplus_gpce5_device::reset_lvd_ctrl_w(u16 data)
{
	m_reset_lvd_ctrl = (m_reset_lvd_ctrl & 0xe000 & ~data) | (data & 0x0003);
}

void generalplus_gpce5_device::watchdog_clear_w(u16 data)
{
}

// The high speed oscillator stops, and with it everything but the 32kHz
// timebases, until an enabled interrupt or a change on a pin that may wake the
// system. The program carries on with the next instruction then.
void generalplus_gpce5_device::system_sleep_w(u16 data)
{
	LOGMASKED(LOG_SYSTEM, "%s: system_sleep_w %04x\n", machine().describe_context(), data);
	if (data != 0x5555)
		return;

	if ((m_int_status[0] & (m_int_ctrl[0] | INT_KEY)) || (m_int_status[1] & m_int_ctrl[1]))
		return;

	timers_hold();
	m_sleeping = true;
	suspend(SUSPEND_REASON_HALT, true);
}

u16 generalplus_gpce5_device::cache_ctrl_r()
{
	return m_cache_ctrl;
}

void generalplus_gpce5_device::cache_ctrl_w(u16 data)
{
	// bit 1 clears the cache, and reads as 0 once that is done
	m_cache_ctrl = data & 0x0001;
}


// Audio

void generalplus_gpce5_device::update_dac(unsigned channel)
{
	// the output needs both the PWM block and its output enabled, or the
	// current DAC; the lowest gain setting mutes it
	bool const enabled = (((m_audio_ctrl[0] & 0x0300) == 0x0300) || BIT(m_audio_ctrl[2], 2)) && (m_audio_ctrl[0] & 0x003f);
	s16 sample = enabled ? s16(m_audio_data[channel]) : 0;
	if (BIT(m_audio_ctrl[1], channel * 8 + 3))
		sample /= 2;
	m_dac[channel]->write(sample);
}

template <unsigned Channel>
u16 generalplus_gpce5_device::audio_data_r()
{
	return m_audio_data[Channel];
}

template <unsigned Channel>
void generalplus_gpce5_device::audio_data_w(u16 data)
{
	m_audio_data[Channel] = data;
	if (!BIT(m_audio_ctrl[1], Channel * 8, 2))
		update_dac(Channel);
}

template <unsigned Reg>
u16 generalplus_gpce5_device::audio_ctrl_r()
{
	return m_audio_ctrl[Reg - 1];
}

template <unsigned Reg>
void generalplus_gpce5_device::audio_ctrl_w(u16 data)
{
	LOGMASKED(LOG_AUDIO, "%s: audio_ctrl%u_w %04x\n", machine().describe_context(), Reg, data);
	m_audio_ctrl[Reg - 1] = data;
	update_dac(0);
	update_dac(1);
}


// Comparator ADC
//
// A capacitor is charged after its discharge switch is opened, and a counter
// runs until it reaches the input voltage. The count for a given voltage
// depends on the chip, programs compare it with the one for the internal
// reference; one count per millivolt is used here.

void generalplus_gpce5_device::adc_start()
{
	// TODO: conversions started by a timer
	if (!BIT(m_adc_ctrl0, 0) || BIT(m_adc_ctrl0, ADC_DISCHARGE) || !BIT(m_adc_ctrl1, 0))
		return;

	unsigned const channel = BIT(m_adc_ctrl0, 10, 3);
	if (channel == 7)
		m_adc_data = ADC_V12_MILLIVOLTS;
	else if (channel < m_adc_in.size())
		m_adc_data = m_adc_in[channel]();
	else
		m_adc_data = 0;

	LOGMASKED(LOG_ADC, "%s: conversion of channel %u, %u\n", machine().describe_context(), channel, m_adc_data);
	unsigned const sample_hold = (BIT(m_adc_ctrl0, 8, 2) + 1) * 2;
	m_adc_timer->adjust(attotime::from_usec(sample_hold) + attotime::from_ticks(m_adc_data, clock()));
}

TIMER_CALLBACK_MEMBER(generalplus_gpce5_device::adc_done)
{
	m_adc_status |= ADC_STATUS_DONE;
	raise_interrupt(0, INT_ADC);
}

u16 generalplus_gpce5_device::adc_ctrl0_r()
{
	return m_adc_ctrl0;
}

void generalplus_gpce5_device::adc_ctrl0_w(u16 data)
{
	u16 const old = m_adc_ctrl0;
	m_adc_ctrl0 = data;
	if (BIT(data, ADC_DISCHARGE))
		m_adc_timer->adjust(attotime::never);
	else if (BIT(old, ADC_DISCHARGE))
		adc_start();
}

u16 generalplus_gpce5_device::adc_ctrl1_r()
{
	return m_adc_ctrl1;
}

void generalplus_gpce5_device::adc_ctrl1_w(u16 data)
{
	u16 const old = m_adc_ctrl1;
	m_adc_ctrl1 = data;
	if (BIT(data & ~old, 0))
		adc_start();
}

u16 generalplus_gpce5_device::adc_status_r()
{
	return m_adc_status;
}

void generalplus_gpce5_device::adc_status_w(u16 data)
{
	m_adc_status &= ~(data & ADC_STATUS_FLAGS);
}

u16 generalplus_gpce5_device::adc_data_r()
{
	return m_adc_data;
}


// SPI1 and SPI2
//
// Bytes are exchanged as soon as they are written; the time they take to be
// shifted out only shows in the FIFO level and the busy flag.

u32 generalplus_gpce5_device::spi_byte_clocks(unsigned which) const
{
	unsigned const select = m_spi[which].ctrl & 0x0007;
	unsigned divider;
	if (which == 0)
		divider = (select == 7) ? 16 : (select + 1);
	else
		divider = 2 << std::min(select, 6U); // TODO: 7 is the timer A rate

	return divider * 8;
}

unsigned generalplus_gpce5_device::spi_tx_pending(unsigned which) const
{
	attotime const now = machine().time();
	if (m_spi[which].tx_end <= now)
		return 0;

	return unsigned((m_spi[which].tx_end - now).as_ticks(clock()) / spi_byte_clocks(which)) + 1;
}

void generalplus_gpce5_device::spi_transfer(unsigned which, u8 data)
{
	spi_port &spi = m_spi[which];
	spi.tx_end = std::max(spi.tx_end, machine().time()) + attotime::from_ticks(spi_byte_clocks(which), clock());

	devcb_write8 &tx = which ? m_spi2_tx : m_spi1_tx;
	devcb_read8 &rx = which ? m_spi2_rx : m_spi1_rx;
	tx(data);
	u8 const received = rx();
	if (spi.rx_count < SPI_FIFO_DEPTH)
		spi.rx_fifo[spi.rx_count++] = received;
	else
		spi.rx_status |= 0x0100; // overwrite error
}

// the chip select is either GPIO or, with the SPI controlling it, high unless
// manual mode asks for it to be low
void generalplus_gpce5_device::update_spi1_cs()
{
	u8 state;
	if (BIT(m_spi[0].ctrl, SPI_CTRL_CS))
		state = BIT(m_spi[0].ctrl, SPI_CTRL_AUTO) | BIT(m_spi[0].man_ctrl, SPI_MAN_CS);
	else
		state = BIT(m_port[2].output | ~m_port[2].output_mask, SPI1_CS_PIN);

	if (state != m_spi1_cs)
	{
		m_spi1_cs = state;
		m_spi1_cs_cb(state);
	}
}

template <unsigned Which>
u16 generalplus_gpce5_device::spi_ctrl_r()
{
	return m_spi[Which].ctrl | (spi_tx_pending(Which) ? 0x0008 : 0x0000);
}

template <unsigned Which>
void generalplus_gpce5_device::spi_ctrl_w(u16 data)
{
	if (m_spi[Which].ctrl != data)
		LOGMASKED(LOG_SPI, "%s: spi_ctrl_w<%u> %04x\n", machine().describe_context(), Which, data);

	if (data & SPI_CTRL_RESET)
	{
		m_spi[Which].rx_count = 0;
		m_spi[Which].rx_status &= ~0x0100;
		m_spi[Which].tx_end = attotime::zero;
	}

	// the reset bit clears itself
	m_spi[Which].ctrl = data & ~(SPI_CTRL_RESET | 0x0008);
	if (Which == 0)
		update_spi1_cs();
}

template <unsigned Which>
u16 generalplus_gpce5_device::spi_tx_status_r()
{
	unsigned const pending = spi_tx_pending(Which);

	// the byte being shifted out isn't in the FIFO any more
	return m_spi[Which].tx_status | (pending ? std::min(pending - 1, 7U) : 0);
}

template <unsigned Which>
void generalplus_gpce5_device::spi_tx_status_w(u16 data)
{
	// TODO: interrupts
	m_spi[Which].tx_status = data & 0x4070;
}

template <unsigned Which>
void generalplus_gpce5_device::spi_tx_data_w(u16 data)
{
	spi_transfer(Which, data & 0xff);
}

template <unsigned Which>
u16 generalplus_gpce5_device::spi_rx_status_r()
{
	spi_port const &spi = m_spi[Which];
	return spi.rx_status | ((spi.rx_count == SPI_FIFO_DEPTH) ? 0x0200 : 0x0000) | (spi.rx_count & 0x07);
}

template <unsigned Which>
void generalplus_gpce5_device::spi_rx_status_w(u16 data)
{
	// TODO: interrupts
	m_spi[Which].rx_status = (m_spi[Which].rx_status & 0x0100) | (data & 0x4070);
}

template <unsigned Which>
u16 generalplus_gpce5_device::spi_rx_data_r()
{
	spi_port &spi = m_spi[Which];
	u8 const data = spi.rx_fifo[0];
	if (!machine().side_effects_disabled() && spi.rx_count)
	{
		std::copy(&spi.rx_fifo[1], &spi.rx_fifo[SPI_FIFO_DEPTH], &spi.rx_fifo[0]);
		spi.rx_count--;
	}
	return data;
}

template <unsigned Which>
u16 generalplus_gpce5_device::spi_misc_r()
{
	spi_port const &spi = m_spi[Which];
	unsigned const pending = spi_tx_pending(Which);

	u16 data = spi.misc;
	if (pending) data |= 0x0010;
	if (spi.rx_count == SPI_FIFO_DEPTH) data |= 0x0008;
	if (spi.rx_count) data |= 0x0004;
	if (pending <= SPI_FIFO_DEPTH) data |= 0x0002;
	if (pending <= 1) data |= 0x0001;
	return data;
}

template <unsigned Which>
void generalplus_gpce5_device::spi_misc_w(u16 data)
{
	m_spi[Which].misc = data & 0x0300;
}

template <unsigned Which>
u16 generalplus_gpce5_device::spi_man_ctrl_r()
{
	return m_spi[Which].man_ctrl;
}

template <unsigned Which>
void generalplus_gpce5_device::spi_man_ctrl_w(u16 data)
{
	m_spi[Which].man_ctrl = data;
	if (Which == 0)
	{
		update_spi1_cs();
	}
	else if (BIT(data, SPI_MAN_TX_DMA))
	{
		for (unsigned channel = 0; channel < DMA_CHANNELS; channel++)
		{
			if (BIT(m_dma[channel].ctrl0, 0) && (BIT(m_dma[channel].ctrl0, 12, 4) == DMA_REQUEST_SPI2))
				dma_start(channel);
		}
	}
}

u16 generalplus_gpce5_device::spi_bank_r()
{
	return m_spi_bank;
}

void generalplus_gpce5_device::spi_bank_w(u16 data)
{
	m_spi_bank = data & 0x001f;
}


// DMA
//
// The data is moved at once; the channel stays busy for the time the transfer
// takes, and programs don't touch the buffers until it is done.
//
// SPI2 has its own enable for sending with DMA. Programs set it to start every
// transfer, after the channel is set up and the chip is selected, and never
// clear it, so it has to go off by itself when the transfer is over.

void generalplus_gpce5_device::dma_start(unsigned channel)
{
	dma_channel &dma = m_dma[channel];
	if (dma.busy)
		return;

	unsigned const request = BIT(dma.ctrl0, 12, 4);
	int const source_step = BIT(dma.ctrl0, 5);
	int const dest_step = BIT(dma.ctrl0, 4);
	LOGMASKED(LOG_DMA, "%s: DMA%u ctrl %04x, %04x words from %04x to %04x\n", machine().describe_context(), channel + 1, dma.ctrl0, dma.count, dma.source, dma.dest);

	address_space &program = space(AS_PROGRAM);
	u16 source = dma.source;
	u16 dest = dma.dest;
	for (unsigned i = 0; i < dma.count; i++)
	{
		program.write_word(dest, program.read_word(source));
		source += source_step;
		dest += dest_step;
	}

	dma.busy = true;
	u32 const word_clocks = (request == DMA_REQUEST_SPI2) ? spi_byte_clocks(1) : 2;
	m_dma_timer[channel]->adjust(attotime::from_ticks(u64(dma.count) * word_clocks, clock()), channel);
}

void generalplus_gpce5_device::dma_stop(unsigned channel)
{
	m_dma[channel].busy = false;
	m_dma_timer[channel]->adjust(attotime::never);
}

TIMER_CALLBACK_MEMBER(generalplus_gpce5_device::dma_done)
{
	m_dma[param].busy = false;
	m_dma[param].ctrl0 &= ~0x0001;
	if (BIT(m_dma[param].ctrl0, 12, 4) == DMA_REQUEST_SPI2)
		m_spi[1].man_ctrl &= ~(1 << SPI_MAN_TX_DMA);
	m_dma_intsts |= 1 << param;
	if (BIT(m_dma[param].ctrl0, 1))
		raise_interrupt(0, param ? INT_DMA2 : INT_DMA1);
}

u16 generalplus_gpce5_device::dma_intsts_r()
{
	return m_dma_intsts;
}

void generalplus_gpce5_device::dma_intsts_w(u16 data)
{
	m_dma_intsts &= ~data;
}

template <unsigned Channel>
u16 generalplus_gpce5_device::dma_r(offs_t offset)
{
	dma_channel const &dma = m_dma[Channel];
	switch (offset)
	{
	case 0: return dma.ctrl0;
	case 1: return dma.ctrl1 | (dma.busy ? 0x0100 : 0x0000);
	case 2: return dma.count;
	case 3: return dma.source;
	case 5: return dma.dest;
	default: return 0;
	}
}

template <unsigned Channel>
void generalplus_gpce5_device::dma_w(offs_t offset, u16 data)
{
	dma_channel &dma = m_dma[Channel];
	switch (offset)
	{
	case 0:
		dma.ctrl0 = data;
		if (!BIT(data, 0))
			dma_stop(Channel);
		else if ((BIT(data, 12, 4) == DMA_REQUEST_SPI2) && BIT(m_spi[1].man_ctrl, SPI_MAN_TX_DMA))
			dma_start(Channel);
		else if ((BIT(data, 12, 4) != DMA_REQUEST_SPI2) && (BIT(data, 12, 4) != DMA_REQUEST_MEM))
			logerror("%s: DMA%u request %u isn't supported\n", machine().describe_context(), Channel + 1, BIT(data, 12, 4));
		break;

	case 1:
		dma.ctrl1 = data & 0x000c;
		if (BIT(data, 1))
			dma_stop(Channel);
		else if (BIT(data, 0) && BIT(dma.ctrl0, 0) && (BIT(dma.ctrl0, 12, 4) == DMA_REQUEST_MEM))
			dma_start(Channel);
		break;

	case 2: dma.count = data; break;
	case 3: dma.source = data; break;
	case 5: dma.dest = data; break;
	}
}


// UART, only the transmitter for debug output

void generalplus_gpce5_device::uart_data_w(u16 data)
{
	LOGMASKED(LOG_UART, "%s: UART output %02x\n", machine().describe_context(), data & 0xff);
}

u16 generalplus_gpce5_device::uart_status_r()
{
	return 0x0090; // both FIFOs empty
}


// Touch keys
//
// The pad selected sets the rate of an oscillator that timer A counts, while
// timer B runs from the system clock. Once timer A overflows both stop, with
// the time its count took captured from timer B.

void generalplus_gpce5_device::set_touch(unsigned port, unsigned bit, int state)
{
	if (state)
		m_touch_pads[port] |= u16(1) << bit;
	else
		m_touch_pads[port] &= ~(u16(1) << bit);
}

u32 generalplus_gpce5_device::touch_clock(unsigned select) const
{
	return (select >= 2) ? (clock() >> (select - 2)) : 0;
}

void generalplus_gpce5_device::touch_start()
{
	u16 const ctrl = m_touch_ctrl[1];
	unsigned const select = BIT(ctrl, 10, 3);
	u32 rate = touch_clock(select);
	if (select == 1)
		rate = BIT(m_touch_pads[BIT(ctrl, 2)], BIT(ctrl, 4, 4)) ? TOUCH_RATE_TOUCHED : TOUCH_RATE_IDLE;

	if (rate)
	{
		attotime const duration = attotime::from_ticks(0x10000 - m_touch_count[0], rate);
		u32 const timer_b_rate = touch_clock(BIT(ctrl, 13, 3));
		u32 const elapsed = timer_b_rate ? duration.as_ticks(timer_b_rate) : 0;
		m_touch_timer->adjust(duration, m_touch_count[1] + elapsed);
	}
	else
	{
		logerror("%s: touch timer A started without a clock, control %04x\n", machine().describe_context(), ctrl);
	}
}

TIMER_CALLBACK_MEMBER(generalplus_gpce5_device::touch_done)
{
	m_touch_capture = u16(param);
	m_touch_count[0] = m_touch_data[0];
	m_touch_count[1] = m_touch_capture;
	raise_interrupt(1, INT2_TOUCH_A | ((param > 0xffff) ? INT2_TOUCH_B : 0));
}

u16 generalplus_gpce5_device::touch_ctrl_r(offs_t offset)
{
	return m_touch_ctrl[offset];
}

void generalplus_gpce5_device::touch_ctrl_w(offs_t offset, u16 data)
{
	u16 const old = m_touch_ctrl[offset];
	m_touch_ctrl[offset] = data;

	if (!BIT(m_touch_ctrl[0], TOUCH_ENABLE) || !BIT(m_touch_ctrl[1], TOUCH_START))
		m_touch_timer->adjust(attotime::never);
	else if ((offset == 0) ? BIT(~old, TOUCH_ENABLE) : BIT(~old, TOUCH_START))
		touch_start();
}

u16 generalplus_gpce5_device::touch_timer_r(offs_t offset)
{
	return BIT(offset, 0) ? m_touch_count[offset >> 1] : m_touch_data[offset >> 1];
}

void generalplus_gpce5_device::touch_timer_w(offs_t offset, u16 data)
{
	// writing any value to a counter reloads it
	if (BIT(offset, 0))
		m_touch_count[offset >> 1] = m_touch_data[offset >> 1];
	else
		m_touch_data[offset >> 1] = data;
}

u16 generalplus_gpce5_device::touch_capture_r()
{
	return m_touch_capture;
}
