/* SPDX-License-Identifier: Zlib */
/*
 * Lumiere GPU
 * Copyright (C) 2026 Awe Morris
 */

/*
 * Plain-C bridge boundary between the mirrored GHCI world (ghci/bridge.c)
 * and the Linux module glue (ghci/glue.c).  Uses only standard C scalar
 * types so both worlds include it without colliding headers.
 */

#ifndef IKVF_GHCI_BRIDGE_H
#define IKVF_GHCI_BRIDGE_H

/* Reports that the mirrored GHCI driver objects are linked into ikvf_ghci.ko. */
int ikvf_ghci_present(void);

#endif /* IKVF_GHCI_BRIDGE_H */
