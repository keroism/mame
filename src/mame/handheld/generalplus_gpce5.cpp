// license:BSD-3-Clause
// copyright-holders:keroism

/*
    Handhelds with a GeneralPlus GPCE36xx / GPCE5xx series SoC


    Bitzee Doghouse (Spin Master, T.22909)

    - GPCE500A
    - XM25QH64C 8MB SPI flash, holds the program and all of the data
    - 1.77" 128x160 colour LCD with an ST7735 type controller on SPI2, lit by
      four white LEDs
    - PAN1026 2.4GHz radio on the SPI2 clock pin, driven in software
    - push button, two touch sensitive switches wired in parallel, and a spring
      switch that closes when the unit is shaken or tilted
    - speaker, 3 AAA batteries

    The LCD is drawn at 21x26, as blocks of 6x6 pixels.

    IOA3   out  LCD power, active low
    IOA5   out  LCD data / command
    IOA6   out  LCD reset, active low
    IOA7   in   battery voltage through a 510k/430k divider
    IOA8   in   push button
    IOA9   in   touch switches
    IOA11  out  LCD backlight
    IOA14  out  low side of the battery voltage divider
    IOB0   out  radio chip select, active low
    IOB10  in   LCD tearing effect
    IOB11  in   shake switch
    IOB12  out  LCD chip select, active low
    IOB13  out  LCD and radio clock
    IOB14  i/o  radio data
    IOB15  out  LCD data
    IOC1   in   debugger clock and reset, high
    IOC2-7      SPI flash

    The pet is saved in one of the security registers of the flash, not in the
    main array, so it isn't part of the dump.

    Asleep, the unit only reacts to the button, which has to be held for about
    two seconds.

    The radio is used to visit the pet of another unit, by going to the park with
    both of them. To try that with two instances of MAME, set them up as
    described in machine/radio_link.cpp and give each its own nvram_directory.
*/

#include "emu.h"

#include "machine/generalplus_gpce5_soc.h"
#include "machine/generic_spi_flash.h"
#include "machine/pan1026.h"
#include "machine/radio_link.h"
#include "video/st7735_lcdc.h"

#include "screen.h"
#include "speaker.h"


namespace {

class bitzee_doghouse_state : public driver_device
{
public:
	bitzee_doghouse_state(const machine_config &mconfig, device_type type, const char *tag) :
		driver_device(mconfig, type, tag),
		m_maincpu(*this, "maincpu"),
		m_spiflash(*this, "spiflash"),
		m_lcdc(*this, "lcdc"),
		m_radio(*this, "radio"),
		m_radio_link(*this, "radio_link"),
		m_spirom(*this, "spi")
	{ }

	void bitzeedh(machine_config &config) ATTR_COLD;

protected:
	virtual void machine_start() override ATTR_COLD;

private:
	void porta_w(offs_t offset, u16 data, u16 mem_mask);
	void portb_w(offs_t offset, u16 data, u16 mem_mask);
	void spi2_w(u8 data);
	u16 battery_r();

	u32 screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect);

	required_device<generalplus_gpce5_device> m_maincpu;
	required_device<generic_spi_flash_device> m_spiflash;
	required_device<st7735_lcdc_device> m_lcdc;
	required_device<pan1026_device> m_radio;
	required_device<radio_link_device> m_radio_link;
	required_memory_region m_spirom;

	u8 m_lcd_power = 0;
	u8 m_lcd_backlight = 0;
	u8 m_lcd_rs = 0;
	u8 m_lcd_cs = 1;
	u8 m_battery_measure = 0;
};


static INPUT_PORTS_START( bitzeedh )
	PORT_START("BUTTONS")
	PORT_BIT( 0x01, IP_ACTIVE_HIGH, IPT_BUTTON1 ) PORT_NAME("Button") PORT_WRITE_LINE_DEVICE_MEMBER("maincpu", FUNC(generalplus_gpce5_device::porta_w<8>))
	PORT_BIT( 0x02, IP_ACTIVE_HIGH, IPT_BUTTON2 ) PORT_NAME("Touch") PORT_WRITE_LINE_DEVICE_MEMBER("maincpu", FUNC(generalplus_gpce5_device::porta_w<9>))
	PORT_BIT( 0x04, IP_ACTIVE_HIGH, IPT_BUTTON3 ) PORT_NAME("Shake") PORT_WRITE_LINE_DEVICE_MEMBER("maincpu", FUNC(generalplus_gpce5_device::portb_w<11>))
INPUT_PORTS_END


void bitzee_doghouse_state::machine_start()
{
	m_spiflash->set_rom_ptr(m_spirom->base());
	m_spiflash->set_rom_size(m_spirom->bytes());

	m_maincpu->portc_w<1>(1);

	save_item(NAME(m_lcd_power));
	save_item(NAME(m_lcd_backlight));
	save_item(NAME(m_lcd_rs));
	save_item(NAME(m_lcd_cs));
	save_item(NAME(m_battery_measure));
}

void bitzee_doghouse_state::porta_w(offs_t offset, u16 data, u16 mem_mask)
{
	// the LCD supply is held off by a pull-up, and nothing lights the
	// backlight, while their pins aren't driven
	m_lcd_power = BIT(~data & mem_mask, 3);
	m_lcd_backlight = BIT(data, 11);
	m_lcd_rs = BIT(data, 5);
	m_battery_measure = BIT(~data & mem_mask, 14);

	// Switching the supply off doesn't reset the controller by itself: the
	// demo turns the LCD off when it ends and just turns it back on for the
	// next run, without setting it up again. The lines to it are left high, so
	// they may well keep it powered.
	m_lcdc->reset_w(BIT(data, 6));
}

void bitzee_doghouse_state::portb_w(offs_t offset, u16 data, u16 mem_mask)
{
	m_lcd_cs = BIT(data | ~mem_mask, 12);

	m_radio->csn_w(BIT(data | ~mem_mask, 0));
	m_radio->data_w(BIT(data, 14));
	m_radio->sck_w(BIT(data, 13));
}

void bitzee_doghouse_state::spi2_w(u8 data)
{
	if (m_lcd_cs)
		return;

	if (m_lcd_rs)
		m_lcdc->lcdc_data_w(data);
	else
		m_lcdc->lcdc_command_w(data);
}

// three fresh AAA batteries, in millivolts after the divider; without its low
// side the divider just pulls the pin up
u16 bitzee_doghouse_state::battery_r()
{
	return m_battery_measure ? 2060 : 3300;
}

u32 bitzee_doghouse_state::screen_update(screen_device &screen, bitmap_rgb32 &bitmap, const rectangle &cliprect)
{
	if (!m_lcd_power || !m_lcd_backlight)
	{
		bitmap.fill(rgb_t::black(), cliprect);
		return 0;
	}

	return m_lcdc->render_to_bitmap(screen, bitmap, cliprect);
}

void bitzee_doghouse_state::bitzeedh(machine_config &config)
{
	GPCE5(config, m_maincpu, 81'920'000, "spi"); // internal oscillator
	m_maincpu->add_route(ALL_OUTPUTS, "speaker", 1.0);
	m_maincpu->port_out<0>().set(FUNC(bitzee_doghouse_state::porta_w));
	m_maincpu->port_out<1>().set(FUNC(bitzee_doghouse_state::portb_w));
	m_maincpu->spi1_cs().set([this] (int state) { if (state) m_spiflash->set_ready(); });
	m_maincpu->spi1_tx().set(m_spiflash, FUNC(generic_spi_flash_device::write));
	m_maincpu->spi1_rx().set(m_spiflash, FUNC(generic_spi_flash_device::read));
	m_maincpu->spi2_tx().set(FUNC(bitzee_doghouse_state::spi2_w));
	m_maincpu->adc_in<4>().set(FUNC(bitzee_doghouse_state::battery_r));

	GENERIC_SPI_FLASH(config, m_spiflash);
	m_spiflash->set_jedec_manufacturer(0x20);
	m_spiflash->set_jedec_memtype(0x40);
	m_spiflash->set_jedec_capacity(0x17);
	m_spiflash->set_device_id(0x16);
	m_spiflash->set_security_registers(3);

	screen_device &screen(SCREEN(config, "screen").set_lcd());
	// Lines take (5 * 2 + 40) cycles of the LCD's 850kHz oscillator, with 60 + 2
	// of them before and 60 after the picture, as set through FRMCTR1. The pixel
	// clock isn't a real one, it only gives these lines a width.
	screen.set_raw(850'000 * 3, 150, 0, 128, 60 + 160 + 62, 0, 160);
	screen.set_screen_update(FUNC(bitzee_doghouse_state::screen_update));
	screen.screen_vblank().set(m_maincpu, FUNC(generalplus_gpce5_device::portb_w<10>));

	ST7735(config, m_lcdc, 0);
	m_lcdc->set_rotate_portrait(false);

	PAN1026(config, m_radio, 16_MHz_XTAL);
	m_radio->data_cb().set(m_maincpu, FUNC(generalplus_gpce5_device::portb_w<14>));
	m_radio->set_air_callback(m_radio_link, FUNC(radio_link_device::send));

	RADIO_LINK(config, m_radio_link);
	m_radio_link->set_receive_callback(m_radio, FUNC(pan1026_device::air_w));

	SPEAKER(config, "speaker").front_center();
}


ROM_START( bitzeedh )
	ROM_REGION16_LE( 0x800000, "spi", 0 )
	ROM_LOAD( "bitzee_doghouse_xm25qh64c.u3", 0x000000, 0x800000, CRC(0963e24c) SHA1(a95cc51433263c50a46825ab8ad0f8f3c55d67be) )
ROM_END

} // anonymous namespace


//    year  name      parent  compat  machine   input     class                  init        company        fullname           flags
CONS( 2026, bitzeedh, 0,      0,      bitzeedh, bitzeedh, bitzee_doghouse_state, empty_init, "Spin Master", "Bitzee Doghouse", MACHINE_IMPERFECT_SOUND | MACHINE_SUPPORTS_SAVE )
