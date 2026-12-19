// license:BSD-3-Clause
// copyright-holders:keroism
/*
    TamaSma Card slot

    TamaSma Cards plug into the Tamagotchi Smart and carry an SPI NOR flash
    of 128KB to 2MB: a KHIC KH25L8005 on the 1MB cards and a Macronix
    MX25L1605 on Nizoo Friends. The slot is hot-pluggable: the game watches
    card detect and switches the card's supply on to read it.

    The flash is modelled as a Macronix part of the image's size, which is
    what both chips are. Writes and erases complete at once, and the block
    protect bits are stored without protecting anything.

    The game writes to a card as it downloads from it, to record the
    Tamagotchi Smart it went to. What it writes is kept in the NVRAM
    directory, named after the card image, so the image file itself is never
    changed; deleting that file gives back the card as it was dumped.

    A card in the slot at power on can also carry a firmware update, which
    the game copies over its own flash before it stops with the screen off;
    remove the card and reset to start the new firmware. Images of up to 16MB
    are taken for such cards.
*/

#include "emu.h"
#include "tamasma_card.h"

#include <algorithm>

#define LOG_CMD (1U << 1)

//#define VERBOSE (LOG_GENERAL | LOG_CMD)
#include "logmacro.h"

#define LOGCMD(...) LOGMASKED(LOG_CMD, __VA_ARGS__)


DEFINE_DEVICE_TYPE(TAMASMA_CARD_SLOT, tamasma_card_slot_device, "tamasma_card_slot", "TamaSma Card slot")


tamasma_card_slot_device::tamasma_card_slot_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock) :
	device_t(mconfig, TAMASMA_CARD_SLOT, tag, owner, clock),
	device_rom_image_interface(mconfig, *this),
	m_dirty(false),
	m_powered(false),
	m_selected(false),
	m_deep_power_down(false),
	m_status(0),
	m_command(0),
	m_step(0),
	m_addr(0),
	m_page_count(0),
	m_out(0xff)
{
}

void tamasma_card_slot_device::device_start()
{
	save_item(NAME(m_page));
	save_item(NAME(m_powered));
	save_item(NAME(m_selected));
	save_item(NAME(m_deep_power_down));
	save_item(NAME(m_status));
	save_item(NAME(m_command));
	save_item(NAME(m_step));
	save_item(NAME(m_addr));
	save_item(NAME(m_page_count));
	save_item(NAME(m_out));
}

std::pair<std::error_condition, std::string> tamasma_card_slot_device::call_load()
{
	const u32 size = loaded_through_softlist() ? get_software_region_length("rom") : length();
	if (size < 0x10000 || size > 0x1000000 || (size & (size - 1)))
		return std::make_pair(image_error::INVALIDLENGTH, "Card image must be a power of 2 from 64KB to 16MB");

	std::vector<u8> data(size);
	if (loaded_through_softlist())
		std::copy_n(get_software_region("rom"), size, data.begin());
	else if (fread(data.data(), size) != size)
		return std::make_pair(image_error::UNSPECIFIED, "Error reading card image");

	// what the game wrote to the card before takes the place of the image
	m_data = std::move(data);
	battery_load(m_data.data(), size, nullptr);
	m_dirty = false;

	reset_flash();
	return std::make_pair(std::error_condition(), std::string());
}

void tamasma_card_slot_device::call_unload()
{
	if (m_dirty)
		battery_save(m_data.data(), m_data.size());

	m_data.clear();
	m_dirty = false;
	reset_flash();
}

void tamasma_card_slot_device::reset_flash()
{
	m_deep_power_down = false;
	m_status = 0;
	m_command = 0;
	m_step = 0;
	m_page_count = 0;
	m_out = 0xff;
}

void tamasma_card_slot_device::power_w(int state)
{
	if (bool(state) == m_powered)
		return;

	// the flash starts from its power on state each time the slot powers up
	m_powered = state;
	reset_flash();
}

void tamasma_card_slot_device::cs_w(int state)
{
	const bool selected = !state;
	if (selected == m_selected)
		return;

	m_selected = selected;
	if (!m_powered || m_data.empty())
		return;

	if (selected)
	{
		m_command = 0;
		m_step = 0;
	}
	else
	{
		finish_command();
	}
	m_out = 0xff;
}

u8 tamasma_card_slot_device::read()
{
	// MISO floats high unless a selected card drives it
	if (!m_powered || !m_selected || m_data.empty())
		return 0xff;

	return m_out;
}

void tamasma_card_slot_device::write(u8 data)
{
	if (!m_powered || !m_selected || m_data.empty())
		return;

	const u32 mask = m_data.size() - 1;

	if (!m_command)
	{
		start_command(data);
		return;
	}

	switch (m_command)
	{
	case 0x03: // READ
		if (m_step < 3)
		{
			m_addr = (m_addr << 8) | data;
			if (++m_step < 3)
				break;
		}
		m_out = m_data[m_addr++ & mask];
		break;

	case 0x0b: // FAST_READ, with a dummy byte after the address
		if (m_step < 3)
		{
			m_addr = (m_addr << 8) | data;
			m_step++;
			break;
		}
		m_out = m_data[m_addr++ & mask];
		break;

	case 0x02: // PP, programmed into the page when the card is deselected
		if (m_step < 3)
		{
			m_addr = (m_addr << 8) | data;
			m_step++;
			break;
		}
		m_page[(m_addr + m_page_count) & 0xff] = data;
		if (m_page_count < 256)
			m_page_count++;
		break;

	case 0x20: // SE
	case 0x52: // BE
	case 0xd8: // BE
		if (m_step < 3)
		{
			m_addr = (m_addr << 8) | data;
			m_step++;
		}
		break;

	case 0x01: // WRSR
		if (!m_step++ && BIT(m_status, 1))
			m_status = (m_status & 0x03) | (data & 0xfc);
		break;

	case 0x05: // RDSR, repeated for as long as the card stays selected
		m_out = m_status;
		break;

	case 0x9f: // RDID
		m_step++;
		m_out = (m_step == 1) ? 0x20 : (m_step == 2) ? capacity_code() : 0xff;
		break;

	case 0x90: // REMS, after three address bytes: manufacturer and device in turn
	case 0xab: // RES, after three dummy bytes: the device
		if (m_step < 3)
		{
			m_addr = (m_addr << 8) | data;
			if (++m_step < 3)
				break;
		}
		if (m_command == 0x90 && !BIT(m_addr ^ (m_step - 3), 0))
			m_out = 0xc2;
		else
			m_out = capacity_code() - 1;
		m_step++;
		break;

	default:
		break;
	}
}

void tamasma_card_slot_device::start_command(u8 data)
{
	m_command = data;
	m_step = 0;
	m_addr = 0;
	m_page_count = 0;

	// in deep power down only the release is taken
	if (m_deep_power_down && data != 0xab)
	{
		LOGCMD("%s: command %02x ignored in deep power down\n", machine().describe_context(), data);
		m_command = 0xff;
		return;
	}

	switch (data)
	{
	case 0x06: // WREN
		m_status |= 0x02;
		break;

	case 0x04: // WRDI
		m_status &= ~0x02;
		break;

	case 0x05: // RDSR
		m_out = m_status;
		break;

	case 0x9f: // RDID
		m_out = 0xc2;
		break;

	case 0xab: // RES
		m_deep_power_down = false;
		break;

	case 0xb9: // DP
		break;

	case 0x01: // WRSR
	case 0x02: // PP
	case 0x03: // READ
	case 0x0b: // FAST_READ
	case 0x20: // SE
	case 0x52: // BE
	case 0xd8: // BE
	case 0x60: // CE
	case 0xc7: // CE
	case 0x90: // REMS
		break;

	default:
		// an SD card probe also lands here; the flash ignores it
		LOGCMD("%s: unknown command %02x\n", machine().describe_context(), data);
		m_command = 0xff;
		return;
	}

	LOGCMD("%s: command %02x\n", machine().describe_context(), data);
}

void tamasma_card_slot_device::finish_command()
{
	const u32 mask = m_data.size() - 1;
	const bool write_enabled = BIT(m_status, 1);
	u32 erase_size = 0;

	switch (m_command)
	{
	case 0xb9: // DP
		m_deep_power_down = true;
		break;

	case 0x01: // WRSR
		m_status &= ~0x02;
		break;

	case 0x02: // PP
		if (write_enabled && m_step == 3)
		{
			LOGCMD("program %d bytes at %06x\n", m_page_count, m_addr);
			const u32 page = m_addr & mask & ~0xff;
			for (unsigned i = 0; i < m_page_count; i++)
			{
				const u8 offset = (m_addr + i) & 0xff;
				m_data[page | offset] &= m_page[offset];
			}
			m_dirty = m_dirty || m_page_count;
		}
		m_status &= ~0x02;
		break;

	case 0x20: // SE
		erase_size = 0x1000;
		break;

	case 0x52: // BE
	case 0xd8: // BE
		erase_size = 0x10000;
		break;

	case 0x60: // CE
	case 0xc7: // CE
		if (write_enabled)
		{
			LOGCMD("chip erase\n");
			std::fill(m_data.begin(), m_data.end(), 0xff);
			m_dirty = true;
		}
		m_status &= ~0x02;
		break;
	}

	if (erase_size)
	{
		if (write_enabled && m_step == 3)
		{
			LOGCMD("erase %x bytes at %06x\n", erase_size, m_addr);
			const u32 start = m_addr & mask & ~(erase_size - 1);
			std::fill_n(m_data.begin() + start, std::min<u32>(erase_size, m_data.size()), 0xff);
			m_dirty = true;
		}
		m_status &= ~0x02;
	}

	m_command = 0;
	m_step = 0;
}
