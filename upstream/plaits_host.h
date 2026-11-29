/* SPDX-License-Identifier: MIT */
/* Selects the host's port header. Every file of this package that needs
 * something from the firmware around it includes this file and nothing else
 * from outside the package.
 *
 * Order:
 *   1. -DPLAITS_PORT_HEADER='"path/plaits_port.h"' names the header.
 *   2. A directory plaits_port/ next to the directory this package is mounted
 *      in (JamesOS: firmware/plaits/ and firmware/plaits_port/plaits_port.h).
 *   3. port/default/plaits_port.h of this package.
 * What a port header must provide is listed in port/default/plaits_port.h. */
#ifndef PLAITS_HOST_H_
#define PLAITS_HOST_H_

#if defined(PLAITS_PORT_HEADER)
#include PLAITS_PORT_HEADER
#elif defined(__has_include)
#if __has_include("../../plaits_port/plaits_port.h")
#include "../../plaits_port/plaits_port.h"
#else
#include "../port/default/plaits_port.h"
#endif
#else
#include "../port/default/plaits_port.h"
#endif

#endif  /* PLAITS_HOST_H_ */
