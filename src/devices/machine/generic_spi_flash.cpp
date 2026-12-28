// license:BSD-3-Clause
// copyright-holders:David Haywood

// HLE-like implementation for SPI flash ROMs.  Most hosts use the byte
// interface; the pin-level adapter supports software-driven SPI buses.

#include "emu.h"
#include "generic_spi_flash.h"

#include <algorithm>

#define LOG_SPI (1U << 1)

#define VERBOSE     (0)

#include "logmacro.h"

namespace {

constexpr u32 SECURITY_REGISTER_SIZE = 0x100;

} // anonymous namespace

DEFINE_DEVICE_TYPE(GENERIC_SPI_FLASH, generic_spi_flash_device, "generic_spi_flash", "Generic Byte HLE SPI Flash handling")

generic_spi_flash_device::generic_spi_flash_device(const machine_config &mconfig, const char *tag, device_t *owner, u32 clock)
	: device_t(mconfig, GENERIC_SPI_FLASH, tag, owner, clock)
	, device_nvram_interface(mconfig, *this)
	, m_multibyte_status_read(1)
	, m_multibyte_status_write(1)
	, m_device_id(0xff)
	, m_security_count(0)
{
	m_idbytes[0] = 0xfe;
	m_idbytes[1] = 0xfe;
	m_idbytes[2] = 0x00;
}

void generic_spi_flash_device::device_start()
{
	save_item(NAME(m_spi_addr));
	save_item(NAME(m_spi_state));
	save_item(NAME(m_spi_latch));
	save_item(NAME(m_spi_state_step));
	save_item(NAME(m_addr_length));
	save_item(NAME(m_cmd_addr_length));
	save_item(NAME(m_spi_statusreg));
	save_item(NAME(m_spi_configreg));
	save_item(NAME(m_bitbang_cs));
	save_item(NAME(m_bitbang_sck));
	save_item(NAME(m_bitbang_si));
	save_item(NAME(m_bitbang_so));
	save_item(NAME(m_bitbang_input));
	save_item(NAME(m_bitbang_output));
	save_item(NAME(m_bitbang_bits));

	if (m_security_count)
	{
		m_security = std::make_unique<u8 []>(m_security_count * SECURITY_REGISTER_SIZE);
		std::fill_n(m_security.get(), m_security_count * SECURITY_REGISTER_SIZE, 0xff);
		save_pointer(NAME(m_security), m_security_count * SECURITY_REGISTER_SIZE);
	}

	m_spi_statusreg = 0;
	m_spi_configreg = 0;
	m_spi_state_step = 0;
}

void generic_spi_flash_device::device_reset()
{
	m_spi_addr = 0;
	m_addr_length = 3;
	m_cmd_addr_length = 3;
	m_spi_state = 0;
	m_spi_latch = 0;
	m_spi_state_step = 0;
	m_bitbang_cs = 1;
	m_bitbang_sck = 0;
	m_bitbang_si = 1;
	m_bitbang_so = 1;
	m_bitbang_input = 0;
	m_bitbang_output = 0xff;
	m_bitbang_bits = 0;
}

// The 4-byte address commands (12h, 13h, 0Ch, 21h and ECh) work as their
// 3-byte address counterparts, but always take a 4-byte address, whatever
// the address mode.
void generic_spi_flash_device::get_command(u8 data)
{
	m_cmd_addr_length = m_addr_length;

	if (data == COMMAND_01_WRSR)
	{
		LOGMASKED(LOG_SPI, "Set SPI to WRSR, 1 or 2 params required\n");
		m_spi_state = COMMAND_01_WRSR;
	}
	else if (data == COMMAND_9F_RDID)
	{
		LOGMASKED(LOG_SPI, "Set SPI to RDID (Read Identification)\n");
		m_spi_state = COMMAND_9F_RDID;
	}
	else if (data == COMMAND_03_READ)
	{
		LOGMASKED(LOG_SPI, "Set SPI to READ (normal - 3 params needed)\n");
		m_spi_state = COMMAND_03_READ;
	}
	else if (data == COMMAND_13_READ4B)
	{
		LOGMASKED(LOG_SPI, "Set SPI to READ4B (normal, 4-byte address)\n");
		m_spi_state = COMMAND_03_READ;
		m_cmd_addr_length = 4;
	}
	else if (data == COMMAND_05_RDSR)
	{
		LOGMASKED(LOG_SPI, "Set SPI to RDSR (Read Status Register)\n");
		m_spi_state = COMMAND_05_RDSR;
	}
	else if (data == COMMAND_0B_FAST_READ)
	{
		LOGMASKED(LOG_SPI, "Set SPI to FAST READ (fast - 4 params needed)\n");
		m_spi_state = COMMAND_0B_FAST_READ;
	}
	else if (data == COMMAND_0C_FAST_READ4B)
	{
		LOGMASKED(LOG_SPI, "Set SPI to FAST READ4B (fast, 4-byte address)\n");
		m_spi_state = COMMAND_0B_FAST_READ;
		m_cmd_addr_length = 4;
	}
	else if (data == COMMAND_06_WREN)
	{
		LOGMASKED(LOG_SPI, "Set SPI to WREN (Write Enable)\n");
		m_spi_state = READY_FOR_COMMAND;
		m_spi_statusreg |= 0x02;
	}
	else if (data == COMMAND_04_WRDI)
	{
		LOGMASKED(LOG_SPI, "Set SPI to WRDI (Write Disable)\n");
		m_spi_state = READY_FOR_COMMAND;
		m_spi_statusreg &= ~0x02;
	}
	else if (data == COMMAND_02_PP)
	{
		LOGMASKED(LOG_SPI, "Set SPI to PP (Page Program)\n");
		m_spi_state = COMMAND_02_PP;
	}
	else if (data == COMMAND_12_PP4B)
	{
		LOGMASKED(LOG_SPI, "Set SPI to PP4B (Page Program, 4-byte address)\n");
		m_spi_state = COMMAND_02_PP;
		m_cmd_addr_length = 4;
	}
	else if (data == COMMAND_11_UNKNOWN)
	{
		LOGMASKED(LOG_SPI, "Set SPI to COMMAND_11_UNKNOWN\n");
		m_spi_state = COMMAND_11_UNKNOWN;
	}
	else if (data == COMMAND_15_RDCR)
	{
		LOGMASKED(LOG_SPI, "Set SPI to COMMAND_15_RDCR (Read Configuration Register)\n");
		m_spi_state = COMMAND_15_RDCR;
	}
	else if (data == COMMAND_20_SE)
	{
		LOGMASKED(LOG_SPI, "Set SPI to SE (Sector Erase)\n");
		m_spi_state = COMMAND_20_SE;
	}
	else if (data == COMMAND_21_SE4B)
	{
		LOGMASKED(LOG_SPI, "Set SPI to SE4B (Sector Erase, 4-byte address)\n");
		m_spi_state = COMMAND_20_SE;
		m_cmd_addr_length = 4;
	}
	else if (data == COMMAND_31_UNKNOWN)
	{
		LOGMASKED(LOG_SPI, "Set SPI to COMMAND_31_UNKNOWN\n");
		m_spi_state = COMMAND_31_UNKNOWN;
	}
	else if (data == COMMAND_35_RDSR2)
	{
		LOGMASKED(LOG_SPI, "Set SPI to COMMAND_35_RDSR2\n");
		m_spi_state = COMMAND_35_RDSR2;
	}
	else if (data == COMMAND_42_PROGRAM_SECURITY)
	{
		LOGMASKED(LOG_SPI, "Set SPI to Program Security Registers\n");
		m_spi_state = COMMAND_42_PROGRAM_SECURITY;
	}
	else if (data == COMMAND_44_ERASE_SECURITY)
	{
		LOGMASKED(LOG_SPI, "Set SPI to Erase Security Registers\n");
		m_spi_state = COMMAND_44_ERASE_SECURITY;
	}
	else if (data == COMMAND_48_READ_SECURITY)
	{
		LOGMASKED(LOG_SPI, "Set SPI to Read Security Registers\n");
		m_spi_state = COMMAND_48_READ_SECURITY;
	}
	else if (data == COMMAND_4B_RDUID)
	{
		LOGMASKED(LOG_SPI, "Set SPI to RDUID (Read Unique ID)\n");
		m_spi_state = COMMAND_4B_RDUID;
	}
	else if (data == COMMAND_50_VSR_WREN)
	{
		// TODO: Model the volatile status-register write-enable latch when
		// software depends on it.  Current users write an already-zero status.
		LOGMASKED(LOG_SPI, "Accept volatile status register write enable\n");
		m_spi_state = READY_FOR_COMMAND;
	}
	else if (data == COMMAND_60_CE || data == COMMAND_C7_CE)
	{
		// there's no chip select to wait for, so the erase is done at once
		LOGMASKED(LOG_SPI, "Set SPI to CE (Chip Erase)\n");
		if ((m_spi_statusreg & 0x02) && m_spiptr)
			std::fill_n(m_spiptr, m_length, 0xff);
		m_spi_statusreg &= ~0x02;
		m_spi_state = READY_FOR_COMMAND;
	}
	else if (data == COMMAND_66_ENABLE_RESET)
	{
		LOGMASKED(LOG_SPI, "Set SPI to ENABLE_RESET\n");
		m_spi_state = READY_FOR_COMMAND;
	}
	else if (data == COMMAND_90_REMS)
	{
		LOGMASKED(LOG_SPI, "Set SPI to REMS (Read Electronic Manufacturer & Device ID)\n");
		m_spi_state = COMMAND_90_REMS;
	}
	else if (data == COMMAND_99_RESET)
	{
		// must be issued after 66; the part goes back to 3-byte addresses
		LOGMASKED(LOG_SPI, "Set SPI to RESET\n");
		m_addr_length = 3;
		m_spi_state = READY_FOR_COMMAND;
	}
	else if (data == COMMAND_AB_RDP)
	{
		LOGMASKED(LOG_SPI, "Set SPI to RDP (Release from deep power down)\n");
		m_spi_state = READY_FOR_COMMAND;
	}
	else if (data == COMMAND_B9_DP)
	{
		LOGMASKED(LOG_SPI, "Set SPI to DP (deep power down)\n");
		m_spi_state = READY_FOR_COMMAND;
	}
	else if (data == COMMAND_EB_4READ)
	{
		LOGMASKED(LOG_SPI, "Set SPI to 4READ (Quad I/O read with configurable dummy bytes)\n");
		m_spi_state = COMMAND_EB_4READ;
	}
	else if (data == COMMAND_EC_4READ4B)
	{
		LOGMASKED(LOG_SPI, "Set SPI to 4READ4B (Quad I/O read, 4-byte address)\n");
		m_spi_state = COMMAND_EB_4READ;
		m_cmd_addr_length = 4;
	}
	else if (data == COMMAND_F5_RSTQIO)
	{
		// commands are taken a byte at a time, so the bus width doesn't matter
		LOGMASKED(LOG_SPI, "Set SPI to RSTQIO (leave QPI mode)\n");
		m_spi_state = READY_FOR_COMMAND;
	}
	else if (data == COMMAND_FF_CRMR)
	{
		LOGMASKED(LOG_SPI, "Set SPI to CRMR (Continuous Read Mode Reset)\n");
		m_spi_state = READY_FOR_COMMAND;
	}
	else if (data == COMMAND_00_NOP)
	{
		// not a real opcode, clocked out as an idle byte; the part ignores it
		m_spi_state = READY_FOR_COMMAND;
	}
	else if (data == COMMAND_B7_EN4B)
	{
		LOGMASKED(LOG_SPI, "Set SPI to 4-byte address mode\n");
		m_addr_length = 4;
		m_spi_state = READY_FOR_COMMAND;
	}
	else if (data == COMMAND_E9_EX4B)
	{
		LOGMASKED(LOG_SPI, "Set SPI to 3-byte address mode\n");
		m_addr_length = 3;
		m_spi_state = READY_FOR_COMMAND;
	}
	else
	{
		fatalerror("SPI set to unknown/unhandled command %02x\n", data);
	}

	m_spi_state_step = 0;
}

u8 generic_spi_flash_device::next_bitbang_byte() const
{
	switch (m_spi_state)
	{
	case COMMAND_03_READ:
		if (m_spi_state_step >= m_cmd_addr_length && m_spiptr && m_length)
			return m_spiptr[m_spi_addr & (m_length - 1)];
		break;

	case COMMAND_05_RDSR:
		return m_spi_state_step ? 0x00 : m_spi_statusreg;

	case COMMAND_0B_FAST_READ:
		if (m_spi_state_step >= m_cmd_addr_length + 1 && m_spiptr && m_length)
			return m_spiptr[m_spi_addr & (m_length - 1)];
		break;

	case COMMAND_15_RDCR:
		return config_register();

	case COMMAND_35_RDSR2:
		return m_spi_configreg;

	case COMMAND_48_READ_SECURITY:
		if (m_spi_state_step >= m_cmd_addr_length + 1)
		{
			u8 const *const byte = security_byte(m_spi_addr);
			return byte ? *byte : 0xff;
		}
		break;

	case COMMAND_90_REMS:
		if (m_spi_state_step >= 3)
			return BIT(m_spi_state_step, 0) ? m_idbytes[0] : m_device_id;
		break;

	case COMMAND_9F_RDID:
		if (m_spi_state_step < std::size(m_idbytes))
			return m_idbytes[m_spi_state_step];
		break;

	case COMMAND_EB_4READ:
		if (m_spi_state_step >= m_cmd_addr_length + 3 && m_spiptr && m_length)
			return m_spiptr[m_spi_addr & (m_length - 1)];
		break;
	}

	return 0xff;
}

void generic_spi_flash_device::cs_w(int state)
{
	state = state ? 1 : 0;
	if (m_bitbang_cs == state)
		return;

	m_bitbang_cs = state;
	m_spi_state = READY_FOR_COMMAND;
	m_spi_state_step = 0;
	m_bitbang_input = 0;
	m_bitbang_output = 0xff;
	m_bitbang_bits = 0;
	m_bitbang_so = 1;
}

void generic_spi_flash_device::sck_w(int state)
{
	state = state ? 1 : 0;
	if (m_bitbang_sck == state)
		return;

	if (!m_bitbang_cs)
	{
		if (state)
		{
			m_bitbang_input = (m_bitbang_input << 1) | m_bitbang_si;
			if (++m_bitbang_bits == 8)
				write(m_bitbang_input);
		}
		else if (m_bitbang_bits == 8)
		{
			m_bitbang_input = 0;
			m_bitbang_output = next_bitbang_byte();
			m_bitbang_bits = 0;
			m_bitbang_so = BIT(m_bitbang_output, 7);
		}
		else
		{
			m_bitbang_so = BIT(m_bitbang_output, 7 - m_bitbang_bits);
		}
	}

	m_bitbang_sck = state;
}

void generic_spi_flash_device::si_w(int state)
{
	m_bitbang_si = state ? 1 : 0;
}

int generic_spi_flash_device::so_r() const
{
	return m_bitbang_cs ? 1 : m_bitbang_so;
}

// Collect the command's address, which is three bytes normally but four when
// the part has been put in 4-byte address mode or for a 4-byte address
// command (parts larger than 128Mbit need them as the 24-bit address can no
// longer reach the whole device).
// Returns true while address bytes are still being consumed.
bool generic_spi_flash_device::collect_address(u8 data)
{
	if (m_spi_state_step < m_cmd_addr_length)
	{
		if (m_spi_state_step == 0)
			m_spi_addr = 0;
		m_spi_addr = (m_spi_addr << 8) | data;
		m_spi_state_step++;
		return true;
	}
	return false;
}

void generic_spi_flash_device::process_read_command(u8 data)
{
	if (collect_address(data))
		return;

	m_spi_latch = m_spiptr[(m_spi_addr++) & (m_length - 1)];
}

void generic_spi_flash_device::process_hsread_command(u8 data)
{
	if (collect_address(data))
		return;

	if (m_spi_state_step < m_cmd_addr_length + 1)
	{
		/* dummy */  m_spi_state_step++;
		return;
	}

	m_spi_latch = m_spiptr[(m_spi_addr++) & (m_length - 1)];
}

// has configurable dummy bytes?
void generic_spi_flash_device::process_read4_command(u8 data)
{
	if (collect_address(data))
		return;

	if (m_spi_state_step < m_cmd_addr_length + 3)
	{
		/* dummy */  m_spi_state_step++;
		return;
	}

	m_spi_latch = m_spiptr[(m_spi_addr++) & (m_length - 1)];
}

void generic_spi_flash_device::process_write_command(u8 data)
{
	if (collect_address(data))
		return;

	if (m_spi_statusreg & 0x02)
	{
		LOGMASKED(LOG_SPI, "Write SPI data %02x at %08x\n", data, m_spi_addr);
		m_spiptr[(m_spi_addr++) & (m_length - 1)] = data;
	}
	else
	{
		LOGMASKED(LOG_SPI, "Write SPI data %02x at %08x (but write protect enabled)\n", data, m_spi_addr);
	}
}

// there's no chip select to wait for, so the 4KB sector is erased as soon as
// its address is in
void generic_spi_flash_device::process_sector_erase_command(u8 data)
{
	if (collect_address(data))
	{
		if (m_spi_state_step == m_cmd_addr_length)
		{
			LOGMASKED(LOG_SPI, "SPI set to Erase Sector with address %08x\n", m_spi_addr);
			if ((m_spi_statusreg & 0x02) && m_spiptr)
				std::fill_n(m_spiptr + (m_spi_addr & (m_length - 1) & ~0xfff), std::min<size_t>(m_length, 0x1000), 0xff);
			m_spi_statusreg &= ~0x02;
		}
		return;
	}

	LOGMASKED(LOG_SPI, "unexpected byte %02x when writing sector erase address\n", data);
}

// WRSR takes the status register first, then optionally the second register
// (the configuration register on Macronix parts, status register 2 on Winbond
// style parts). WIP and WEL can't be written, and WEL clears once the write
// completes.
void generic_spi_flash_device::process_status_write_command(u8 data)
{
	switch (m_spi_state_step)
	{
	case 0x00:
		LOGMASKED(LOG_SPI, "status write step 1 (status register)\n");
		m_spi_statusreg = data & ~0x03;
		if (m_multibyte_status_write != 0)
			m_spi_state_step++;
		else
			m_spi_state = READY_FOR_COMMAND;
		break;

	case 0x01:
		LOGMASKED(LOG_SPI, "status write step 2 (configuration register)\n");
		m_spi_configreg = data;
		m_spi_state = READY_FOR_COMMAND;
		break;
	}
}

void generic_spi_flash_device::process_status_read_command(u8 data)
{
	switch (m_spi_state_step)
	{
	case 0x00:
		LOGMASKED(LOG_SPI, "status read step 1\n");
		m_spi_latch = m_spi_statusreg;

		if (m_multibyte_status_read != 0)
			m_spi_state_step++;
		else
			m_spi_state = READY_FOR_COMMAND;
		break;

	case 0x01:
		LOGMASKED(LOG_SPI, "status read step 2\n");
		m_spi_latch = 0x00;
		m_spi_state = READY_FOR_COMMAND;
		break;
	}
}

// RDCR as on Macronix parts, where bit 5 (4BYTE) shows the part is in 4-byte
// address mode
u8 generic_spi_flash_device::config_register() const
{
	return m_spi_configreg | ((m_addr_length == 4) ? 0x20 : 0x00);
}

void generic_spi_flash_device::process_config_read_command(u8 data)
{
	switch (m_spi_state_step)
	{
	case 0x00:
		LOGMASKED(LOG_SPI, "process_config_read_command\n");
		m_spi_latch = config_register();
		m_spi_state = READY_FOR_COMMAND;
		break;
	}
}

// status register 2 is the second byte of WRSR
void generic_spi_flash_device::process_status2_read_command(u8 data)
{
	LOGMASKED(LOG_SPI, "status2 read\n");
	m_spi_latch = m_spi_configreg;
	m_spi_state = READY_FOR_COMMAND;
}

void generic_spi_flash_device::process_status_rems_command(u8 data)
{
	switch (m_spi_state_step)
	{
	case 0x00:
		LOGMASKED(LOG_SPI, "REMS step 1\n");
		m_spi_state_step++;
		break;

	case 0x01:
		LOGMASKED(LOG_SPI, "REMS step 2\n");
		m_spi_state_step++;
		break;

	case 0x02:
		LOGMASKED(LOG_SPI, "REMS step 3\n");
		m_spi_state_step++;
		break;

	case 0x03:
		LOGMASKED(LOG_SPI, "REMS step 4\n");
		m_spi_latch = m_idbytes[0];
		m_spi_state_step++;
		break;

	case 0x04:
		LOGMASKED(LOG_SPI, "REMS step 5\n");
		m_spi_latch = m_device_id;
		m_spi_state = READY_FOR_COMMAND;
		break;
	}
}

void generic_spi_flash_device::process_status_rdid_command(u8 data)
{
	switch (m_spi_state_step)
	{
	case 0x00:
		m_spi_latch = m_idbytes[0];
		m_spi_state_step++;
		break;

	case 0x01:
		m_spi_latch = m_idbytes[1];
		m_spi_state_step++;
		break;

	case 0x02:
		m_spi_latch = m_idbytes[2];
		//m_spi_state = READY_FOR_COMMAND; // loops on reading the ID?
		break;
	}
}

// Bits 12 and up of the address select the register, and reads and writes wrap
// around within it.
u8 *generic_spi_flash_device::security_byte(u32 address) const
{
	u32 const which = address >> 12;
	if (!which || (which > m_security_count))
		return nullptr;

	return &m_security[((which - 1) * SECURITY_REGISTER_SIZE) + (address & (SECURITY_REGISTER_SIZE - 1))];
}

void generic_spi_flash_device::process_security_program_command(u8 data)
{
	if (collect_address(data))
		return;

	u8 *const byte = security_byte(m_spi_addr);
	if ((m_spi_statusreg & 0x02) && byte)
	{
		LOGMASKED(LOG_SPI, "Program security register byte %02x at %06x\n", data, m_spi_addr);
		*byte &= data;
	}
	m_spi_addr = (m_spi_addr & ~(SECURITY_REGISTER_SIZE - 1)) | ((m_spi_addr + 1) & (SECURITY_REGISTER_SIZE - 1));
}

// as with the sector erase, done as soon as the address is in
void generic_spi_flash_device::process_security_erase_command(u8 data)
{
	if (collect_address(data) && (m_spi_state_step == m_cmd_addr_length))
	{
		LOGMASKED(LOG_SPI, "Erase security register at %06x\n", m_spi_addr);
		u8 *const start = security_byte(m_spi_addr & ~(SECURITY_REGISTER_SIZE - 1));
		if ((m_spi_statusreg & 0x02) && start)
			std::fill_n(start, SECURITY_REGISTER_SIZE, 0xff);
		m_spi_statusreg &= ~0x02;
	}
}

void generic_spi_flash_device::process_security_read_command(u8 data)
{
	if (collect_address(data))
		return;

	if (m_spi_state_step < m_cmd_addr_length + 1)
	{
		/* dummy */  m_spi_state_step++;
		return;
	}

	u8 const *const byte = security_byte(m_spi_addr);
	m_spi_latch = byte ? *byte : 0xff;
	m_spi_addr = (m_spi_addr & ~(SECURITY_REGISTER_SIZE - 1)) | ((m_spi_addr + 1) & (SECURITY_REGISTER_SIZE - 1));
}

// four dummy bytes, then a 64-bit number that is different for every part; the
// dumps don't have it, so this returns one that is as good as any
void generic_spi_flash_device::process_unique_id_command(u8 data)
{
	if (m_spi_state_step < 4)
	{
		/* dummy */  m_spi_state_step++;
		return;
	}

	m_spi_latch = m_spi_state_step - 4;
	if (m_spi_state_step < 11)
		m_spi_state_step++;
}

void generic_spi_flash_device::write(u8 data)
{
	// not all commands have extra params/reads
	switch (m_spi_state)
	{
	case READY_FOR_COMMAND:
		get_command(data);
		break;

	case COMMAND_01_WRSR:
		process_status_write_command(data);
		break;

	case COMMAND_02_PP:
		process_write_command(data);
		break;

	case COMMAND_03_READ:
		process_read_command(data);
		break;

	case COMMAND_05_RDSR:
		process_status_read_command(data);
		break;

	case COMMAND_0B_FAST_READ:
		process_hsread_command(data);
		break;

	case COMMAND_11_UNKNOWN:
		break;

	case COMMAND_15_RDCR:
		process_config_read_command(data);
		break;

	case COMMAND_20_SE:
		process_sector_erase_command(data);
		break;

	case COMMAND_31_UNKNOWN:
		break;

	case COMMAND_35_RDSR2:
		process_status2_read_command(data);
		break;

	case COMMAND_42_PROGRAM_SECURITY:
		process_security_program_command(data);
		break;

	case COMMAND_44_ERASE_SECURITY:
		process_security_erase_command(data);
		break;

	case COMMAND_48_READ_SECURITY:
		process_security_read_command(data);
		break;

	case COMMAND_4B_RDUID:
		process_unique_id_command(data);
		break;

	case COMMAND_90_REMS:
		process_status_rems_command(data);
		break;

	case COMMAND_9F_RDID:
		process_status_rdid_command(data);
		break;

	case COMMAND_EB_4READ:
		process_read4_command(data);
		break;
	}
}

void generic_spi_flash_device::nvram_default()
{
	if (m_security)
		std::fill_n(m_security.get(), m_security_count * SECURITY_REGISTER_SIZE, 0xff);
}

bool generic_spi_flash_device::nvram_read(util::read_stream &file)
{
	if (m_spiptr == nullptr)
	{
		return false;
	}

	auto const [err, actual] = util::read(file, m_spiptr, m_length);
	if (err || (actual != m_length))
		return false;

	if (m_security)
	{
		size_t const security_length = m_security_count * SECURITY_REGISTER_SIZE;
		auto const [security_err, security_actual] = util::read(file, m_security.get(), security_length);
		return !security_err && (security_actual == security_length);
	}
	return true;
}

bool generic_spi_flash_device::nvram_write(util::write_stream &file)
{
	auto const [err, actual] = util::write(file, m_spiptr, m_length);
	if (err)
		return false;

	if (m_security)
	{
		auto const [security_err, security_actual] = util::write(file, m_security.get(), m_security_count * SECURITY_REGISTER_SIZE);
		return !security_err;
	}
	return true;
}
