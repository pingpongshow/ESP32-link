/* Reed-Solomon over GF(256), 16 check bytes a block: puts right up to 8 wrong bytes in
 * each. Blocks are interleaved, so a short burst is shared between them. */
#ifndef EL_RS_H
#define EL_RS_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
#define EL_RS_PAR 16
#define EL_RS_DATA 87 /* the most data bytes in a block */
#define EL_RS_BLOCKS(n) (((n) + EL_RS_DATA - 1) / EL_RS_DATA)
#define EL_RS_LEN(n) ((n) + EL_RS_BLOCKS(n) * EL_RS_PAR)
void el_rs_init(void); /* before the others */
void el_rs_encode(uint8_t *d, int n);  /* writes the check bytes after d[n-1] */
int el_rs_decode(uint8_t *d, int n);   /* bytes put right, or -1 */
#ifdef __cplusplus
}
#endif
#endif
