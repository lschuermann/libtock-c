#pragma once

// What NimBLE's security manager (ble_sm_alg.c) uses: AES for legacy
// pairing, AES-CMAC and P-256 ECDH for LE Secure Connections.
#define MBEDTLS_AES_C
#define MBEDTLS_AES_ROM_TABLES
#define MBEDTLS_CIPHER_C
#define MBEDTLS_CMAC_C
#define MBEDTLS_BIGNUM_C
#define MBEDTLS_ECP_C
#define MBEDTLS_ECP_DP_SECP256R1_ENABLED
#define MBEDTLS_ECDH_C
