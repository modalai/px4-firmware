/****************************************************************************
 *
 *   Copyright (c) 2016-2020 PX4 Development Team. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * 1. Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 * 2. Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in
 *    the documentation and/or other materials provided with the
 *    distribution.
 * 3. Neither the name PX4 nor the names of its contributors may be
 *    used to endorse or promote products derived from this software
 *    without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
 * LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
 * FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
 * COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
 * INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
 * BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS
 * OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER CAUSED
 * AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
 * LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
 * ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *
 ****************************************************************************/

/**
 * @file I2C.cpp
 *
 * Base class for devices attached via the I2C bus.
 *
 * @todo Bus frequency changes; currently we do nothing with the value
 *       that is supplied.  Should we just depend on the bus knowing?
 */

#include "I2C.hpp"

#if defined(CONFIG_I2C)

#include <px4_platform_common/time.h>
#include <px4_platform_common/px4_config.h>
#include <px4_platform_common/i2c_spi_buses.h>

extern "C" {
	__EXPORT int fc_clear_i2c_bus(int fd);
	__EXPORT void fc_uninitialize_i2c_bus(int fd);
}

namespace device
{

I2C::_config_i2c_bus_func_t  I2C::_config_i2c_bus  = NULL;
I2C::_set_i2c_address_func_t I2C::_set_i2c_address = NULL;
I2C::_i2c_transfer_func_t    I2C::_i2c_transfer    = NULL;

// There is a mutex per I2C bus. A mutex isn't required with normal
// use since per bus I2C accesses are made via work item tied to a per bus thread.
// But it is here anyways in case someone decides to use the bus in some different
// custom code that has a separate thread.
struct I2C::_bus_mutex_t I2C::_bus_mutex[I2C::MAX_I2C_BUS] = {
	{1, PTHREAD_MUTEX_INITIALIZER},
	{2, PTHREAD_MUTEX_INITIALIZER},
	{4, PTHREAD_MUTEX_INITIALIZER},
	{5, PTHREAD_MUTEX_INITIALIZER}
};

I2C::I2C(uint8_t device_type, const char *name, const int bus, const uint16_t address, const uint32_t frequency) :
	CDev(name, nullptr),
	_frequency(frequency / 1000)
{
	_device_id.devid = 0;

	// fill in _device_id fields for a I2C device
	_device_id.devid_s.devtype = device_type;
	_device_id.devid_s.bus_type = DeviceBusType_I2C;
	_device_id.devid_s.bus = bus;
	_device_id.devid_s.address = address;

	PX4_INFO("*** I2C Device ID 0x%x %d", _device_id.devid, _device_id.devid);
}

I2C::I2C(const I2CSPIDriverConfig &config)
	: I2C(config.devid_driver_index, config.module_name, config.bus, config.i2c_address, config.bus_frequency)
{
}

I2C::~I2C()
{
	track_bus_clear_fd(false);
}

// SLPI fds are port indices (currently 0..7). Only use successfully initialized
// devices for the bench test so clearing a bus never changes its clock.
void I2C::track_bus_clear_fd(bool add)
{
	if (_i2c_fd < 0 || _i2c_fd >= 32) {
		return;
	}

	for (auto &entry : _bus_mutex) {
		if (entry._bus == get_device_bus()) {
			const uint32_t bit = 1u << _i2c_fd;
			pthread_mutex_lock(&entry._mutex);
			entry._open_fds = add ? (entry._open_fds | bit) : (entry._open_fds & ~bit);
			pthread_mutex_unlock(&entry._mutex);
			break;
		}
	}
}

int
I2C::init()
{
	int ret = PX4_ERROR;

	if (_i2c_fd != -1) {
		return PX4_OK;
	}

	if (_config_i2c_bus == NULL) {
		PX4_ERR("NULL i2c init function");
		goto out;
	}

	if (_mutex == nullptr) {
		for (int i = 0; i < MAX_I2C_BUS; i++) {
			if (get_device_bus() == _bus_mutex[i]._bus) {
				_mutex = &_bus_mutex[i]._mutex;
				break;
			}
		}

		if (_mutex == nullptr) {
			PX4_ERR("NULL i2c bus mutex");
			goto out;

		} else {
			PX4_INFO("Set up I2C bus mutex for bus %d", get_device_bus());
		}
	}

	pthread_mutex_lock(_mutex);
	// Open the actual I2C device
	_i2c_fd = _config_i2c_bus(get_device_bus(), get_device_address(), _frequency);
	pthread_mutex_unlock(_mutex);

	if (_i2c_fd == -1) {
		PX4_ERR("i2c init failed");
		goto out;
	}

	// call the probe function to check whether the device is present
	ret = probe();

	if (ret != OK) {
		PX4_ERR("i2c probe failed");
		fc_uninitialize_i2c_bus(_i2c_fd);
		_i2c_fd = -1;
		goto out;
	}

	// do base class init, which will create device node, etc
	ret = CDev::init();

	if (ret != OK) {
		PX4_ERR("i2c cdev init failed");
		goto out;
	}

	track_bus_clear_fd(true);

	// tell the world where we are
	// PX4_INFO("on I2C bus %d at 0x%02x", get_device_bus(), get_device_address());

out:

	return ret;
}

int I2C::test_bus_clear(int bus)
{
	for (auto &entry : _bus_mutex) {
		if (entry._bus != bus) {
			continue;
		}

		if (pthread_mutex_lock(&entry._mutex) != 0) {
			PX4_ERR("Could not lock I2C bus %d", bus);
			return PX4_ERROR;
		}

		if (entry._open_fds == 0) {
			pthread_mutex_unlock(&entry._mutex);
			PX4_ERR("No initialized I2C device on bus %d", bus);
			return PX4_ERROR;
		}

		const int fd = __builtin_ctz(entry._open_fds);
		const int rc = fc_clear_i2c_bus(fd);
		pthread_mutex_unlock(&entry._mutex);
		PX4_INFO("fc_clear_i2c_bus bus=%d fd=%d rc=%d", bus, fd, rc);
		return rc;
	}

	PX4_ERR("Invalid I2C bus %d", bus);
	return PX4_ERROR;
}

void
I2C::set_device_address(int address, bool log)
{
	if ((_i2c_fd != PX4_ERROR) && (_set_i2c_address != NULL)) {
		if (log) {
			PX4_INFO("Set i2c address 0x%x, fd %d", address, _i2c_fd);
		}

		pthread_mutex_lock(_mutex);
		_set_i2c_address(_i2c_fd, address);
		pthread_mutex_unlock(_mutex);

		Device::set_device_address(address);
	}
}


int
I2C::transfer(const uint8_t *send, const unsigned send_len, uint8_t *recv, const unsigned recv_len)
{
	int ret = PX4_ERROR;
	unsigned retry_count = 1;

	if ((_i2c_fd != PX4_ERROR) && (_i2c_transfer != NULL)) {
		do {
			// PX4_INFO("transfer out %p/%u  in %p/%u", send, send_len, recv, recv_len);

			pthread_mutex_lock(_mutex);
			ret = _i2c_transfer(_i2c_fd, send, send_len, recv, recv_len);
			pthread_mutex_unlock(_mutex);

			if (ret != PX4_ERROR) { break; }

			px4_usleep(1000);

		} while (retry_count++ < _retries);
	}

	return ret;
}

} // namespace device

#endif
