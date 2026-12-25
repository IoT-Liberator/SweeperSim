// SPDX-License-Identifier: Apache-2.0
// Ends the process as soon as anything of it runs.
#include <stdlib.h>

__attribute__((constructor)) static void die(void) { abort(); }
