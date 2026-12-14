/****************************************************************************
 *
 *   Copyright (c) 2012-2015 PX4 Development Team. All rights reserved.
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

#include "uORBUtils.hpp"
#include <stdio.h>
#include <errno.h>
#include <string.h>
#include <uORB/topics/uORBTopics.hpp>

int uORB::Utils::communicator_topic(char *buf, const struct orb_metadata *meta, uint8_t instance)
{
	if (buf == nullptr || meta == nullptr || instance >= ORB_MULTI_MAX_INSTANCES) {
		return -EINVAL;
	}

	const int len = (instance == 0) ? snprintf(buf, orb_maxpath, "%s", meta->o_name)
			: snprintf(buf, orb_maxpath, "%s:%u", meta->o_name, static_cast<unsigned>(instance));

	return (len < 0 || static_cast<unsigned>(len) >= orb_maxpath) ? -ENAMETOOLONG : PX4_OK;
}

const orb_metadata *uORB::Utils::communicator_parse_topic(const char *name, uint8_t &instance)
{
	if (name == nullptr) {
		return nullptr;
	}

	// The Hexagon SDK headers do not declare strnlen().
	size_t len = 0;

	while (len < orb_maxpath && name[len] != '\0') {
		++len;
	}

	if (len == 0 || len >= orb_maxpath) {
		return nullptr;
	}

	const char *separator = strchr(name, ':');
	const size_t topic_len = separator ? static_cast<size_t>(separator - name) : len;
	unsigned parsed_instance = 0;

	if (separator) {
		// Only one spelling per instance: bare name for zero, no leading zeros otherwise.
		if (separator[1] < '1' || separator[1] > '9') {
			return nullptr;
		}

		for (const char *p = separator + 1; *p != '\0'; ++p) {
			if (*p < '0' || *p > '9') {
				return nullptr;
			}

			parsed_instance = parsed_instance * 10 + (*p - '0');

			if (parsed_instance >= ORB_MULTI_MAX_INSTANCES) {
				return nullptr;
			}
		}
	}

	const orb_metadata *const *topics = orb_get_topics();

	for (size_t i = 0; i < orb_topics_count(); ++i) {
		if (strlen(topics[i]->o_name) == topic_len && strncmp(topics[i]->o_name, name, topic_len) == 0) {
			instance = parsed_instance;
			return topics[i];
		}
	}

	return nullptr;
}

int uORB::Utils::node_mkpath(char *buf, const struct orb_metadata *meta, int *instance)
{
	unsigned len;

	unsigned index = 0;

	if (instance != nullptr) {
		index = *instance;
	}

	len = snprintf(buf, orb_maxpath, "/%s/%s%d", "obj", meta->o_name, index);

	if (len >= orb_maxpath) {
		return -ENAMETOOLONG;
	}

	return OK;
}

//-----------------------------------------------------------------------------
//-----------------------------------------------------------------------------
int uORB::Utils::node_mkpath(char *buf, const char *orbMsgName)
{
	unsigned len;

	unsigned index = 0;

	len = snprintf(buf, orb_maxpath, "/%s/%s%d", "obj", orbMsgName, index);

	if (len >= orb_maxpath) {
		return -ENAMETOOLONG;
	}

	return OK;
}
