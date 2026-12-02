/* SPDX-License-Identifier: Apache-2.0 */
/* The scenarios of the MQTT transport's differential tests (net.h): the
 * network, the broker and the driver's actions (times in ms since the
 * scenario's start).  Each ends with the transport stopped and its sender
 * back at its wait for a start.
 */

#include "net.h"

#define START(t)                                                                                   \
	{                                                                                          \
		t, ACT_START, 0, 0, 0                                                              \
	}
#define START_AT(t, a, b)                                                                          \
	{                                                                                          \
		t, ACT_START, a, b, 0                                                              \
	}
#define SUBMIT(t, n, ms)                                                                           \
	{                                                                                          \
		t, ACT_SUBMIT, n, ms, 384                                                          \
	}
#define REPORT(t, state)                                                                           \
	{                                                                                          \
		t, ACT_REPORT, state, 1, 0                                                         \
	}
#define INFO(t)                                                                                    \
	{                                                                                          \
		t, ACT_INFO, 1, 0, 0                                                               \
	}
#define STATS(t)                                                                                   \
	{                                                                                          \
		t, ACT_STATS, 0, 0, 0                                                              \
	}
#define STOP(t)                                                                                    \
	{                                                                                          \
		t, ACT_STOP, 0, 0, 0                                                               \
	}
#define END(t)                                                                                     \
	{                                                                                          \
		t, ACT_END, 0, 0, 0                                                                \
	}

/* A run: the info and the state, batches, the final state and the stop. */
#define RUN(n, ms)                                                                                 \
	START(0), INFO(1), REPORT(1, 1), SUBMIT(100, n, ms), STATS(100 + (n) * (ms) + 50),         \
		REPORT(100 + (n) * (ms) + 100, 2), STOP(100 + (n) * (ms) + 100)

const struct net_scenario net_scenarios[] = {
	{
		.name = "batches",
		.link_up = true,
		.connack_ms = 3,
		.actions = {RUN(30, 29), STATS(2000), END(3500)},
	},
	{
		.name = "small batches and a status every second",
		.link_up = true,
		.connack_ms = 3,
		.actions =
			{
				START(0),
				INFO(1),
				REPORT(1, 1),
				{100, ACT_SUBMIT, 3, 900, 5},
				{3000, ACT_SUBMIT, 1, 1, 1},
				STATS(3200),
				REPORT(3300, 2),
				STOP(3300),
				STATS(3400),
				END(5000),
			},
	},
	{
		.name = "congestion",
		.link_up = true,
		.connack_ms = 3,
		.stall = {{200, 1700}},
		.actions = {RUN(60, 28), STATS(4000), END(5500)},
	},
	{
		.name = "the broker closes the connection",
		.link_up = true,
		.connack_ms = 3,
		.close_after_raw = 5,
		.actions = {RUN(60, 29), STATS(4000), END(5500)},
	},
	{
		.name = "CONNACK refused",
		.link_up = true,
		.connack = CONNACK_REFUSE,
		.connack_ms = 4,
		.actions = {START(0), INFO(1), SUBMIT(100, 5, 300), STATS(3200), STOP(3500),
			    STATS(3600), END(5000)},
	},
	{
		.name = "CONNACK in two reads",
		.link_up = true,
		.connack = CONNACK_SPLIT,
		.connack_ms = 3,
		.actions = {RUN(10, 29), END(3000)},
	},
	{
		.name = "no CONNACK",
		.link_up = true,
		.connack = CONNACK_NONE,
		.actions = {START(0), INFO(1), SUBMIT(100, 3, 1000), STATS(6000), STOP(11500),
			    STATS(11600), END(13000)},
	},
	{
		.name = "the broker hangs up at once",
		.link_up = true,
		.connack = CONNACK_HANG_UP,
		.connack_ms = 2,
		.actions = {START(0), STATS(2500), STOP(2600), END(4000)},
	},
	{
		.name = "TCP refused",
		.link_up = true,
		.refuse_tcp = true,
		.actions = {START(0), SUBMIT(10, 2, 500), STATS(2100), STOP(2200), END(3500)},
	},
	{
		.name = "Wi-Fi lost and back",
		.link_up = true,
		.link = {{700, false}, {3200, true}},
		.connack_ms = 3,
		.actions = {RUN(150, 29), STATS(6000), END(7500)},
	},
	{
		.name = "no network at the start",
		.link_up = false,
		.link = {{1500, true}},
		.connack_ms = 3,
		.actions = {RUN(80, 29), STATS(4000), END(5500)},
	},
	{
		.name = "a fixed server, another device, idle",
		.link_up = true,
		.connack_ms = 3,
		.actions = {START_AT(0, 1, 1), STATS(2500), STOP(2600), STATS(2700), END(4000)},
	},
	{
		.name = "the start's checks",
		.link_up = true,
		.connack_ms = 3,
		.actions = {START_AT(0, 0, 2), START(10), START(20), STATS(500), STOP(600),
			    START(601), STATS(700), STOP(1700), STATS(1800), END(3000)},
	},
	{
		.name = "a stop while the module takes nothing",
		.link_up = true,
		.connack_ms = 3,
		.stall = {{300, 3000}},
		.actions = {START(0), INFO(1), REPORT(1, 1), SUBMIT(100, 12, 29), REPORT(460, 2),
			    STOP(460), STATS(1000), START(1100), START(3500), STATS(3600),
			    STOP(3700), END(5000)},
	},
	{
		/* Over two keep-alive periods (60 s): the status every
		 * second is the activity, no PINGREQ goes (as in the C).
		 */
		.name = "keep-alive",
		.link_up = true,
		.connack_ms = 3,
		.actions = {START(0), INFO(1), REPORT(1, 1), SUBMIT(30000, 2, 29), STATS(125000),
			    REPORT(125000, 2), STOP(125000), END(126500)},
	},
	{
		.name = "start, stop and start again",
		.link_up = true,
		.connack_ms = 3,
		.actions = {START(0), INFO(1), REPORT(1, 1), SUBMIT(100, 3, 29), STOP(300),
			    START(400), SUBMIT(450, 3, 29), STATS(600), STOP(650), START(700),
			    REPORT(701, 1), SUBMIT(750, 3, 29), STATS(900), REPORT(950, 2),
			    STOP(950), END(2000)},
	},
	{
		.name = "stops before the CONNACK",
		.link_up = true,
		.connack_ms = 50,
		.actions = {START(0), STOP(10), START(20), STOP(30), START(100), SUBMIT(200, 2, 29),
			    STATS(400), STOP(450), STATS(500), END(1500)},
	},
	{
		.name = "sends taken in pieces",
		.link_up = true,
		.connack_ms = 3,
		.send_max = 1000,
		.actions = {RUN(10, 29), END(3000)},
	},
};

const size_t net_scenario_count = sizeof(net_scenarios) / sizeof(net_scenarios[0]);
