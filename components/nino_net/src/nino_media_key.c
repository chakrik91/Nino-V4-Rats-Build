/*
 * Nino's media identity, made on the robot and kept in NVS:
 *   - an ECDSA P-256 key and a self-signed certificate for the media server (port 7777);
 *   - a 32-byte token the app sends as "Authorization: Bearer <token>".
 * The phone gets the token and the certificate's SHA-256 over the PIN-paired
 * BLE link (sirena_net app key) and pins that certificate, as nino_edge pins
 * its server's CA. Nothing here is logged.
 */
#include "nino_net_priv.h"

#include <stdio.h>
#include <string.h>

#include "esp_log.h"
#include "esp_random.h"
#include "mbedtls/ctr_drbg.h"
#include "mbedtls/ecp.h"
#include "mbedtls/entropy.h"
#include "mbedtls/pk.h"
#include "mbedtls/sha256.h"
#include "mbedtls/x509_crt.h"
#include "nvs.h"
#include "sirena_net.h"

static const char *TAG = "nino_key";

#define NVS_NS "media_id"
#define DER_MAX 1024
#define TOKEN_BYTES 32

static uint8_t s_cert[DER_MAX];
static size_t s_cert_len;
static uint8_t s_key[DER_MAX];
static size_t s_key_len;
static char s_token[TOKEN_BYTES * 2 + 1];
static char s_cert_sha[65];
static bool s_ready;

static void to_hex(const uint8_t *in, size_t len, char *out)
{
    static const char digits[] = "0123456789abcdef";
    for (size_t i = 0; i < len; i++) {
        out[2 * i] = digits[in[i] >> 4];
        out[2 * i + 1] = digits[in[i] & 15];
    }
    out[2 * len] = '\0';
}

static int random_bytes(void *ctx, unsigned char *out, size_t len)
{
    (void)ctx;
    esp_fill_random(out, len);
    return 0;
}

/* DER is written at the end of the buffer; move it to the start. */
static size_t keep_der(uint8_t *buf, size_t cap, int written)
{
    if (written <= 0 || (size_t)written > cap) {
        return 0;
    }
    memmove(buf, buf + cap - written, written);
    return (size_t)written;
}

static esp_err_t make_identity(void)
{
    mbedtls_pk_context key;
    mbedtls_x509write_cert crt;
    mbedtls_entropy_context entropy;
    mbedtls_ctr_drbg_context drbg;
    mbedtls_pk_init(&key);
    mbedtls_x509write_crt_init(&crt);
    mbedtls_entropy_init(&entropy);
    mbedtls_ctr_drbg_init(&drbg);
    esp_err_t err = ESP_FAIL;

    const char *personal = "nino_media";
    if (mbedtls_ctr_drbg_seed(&drbg, mbedtls_entropy_func, &entropy,
                              (const unsigned char *)personal, strlen(personal)) != 0 ||
        mbedtls_pk_setup(&key, mbedtls_pk_info_from_type(MBEDTLS_PK_ECKEY)) != 0 ||
        mbedtls_ecp_gen_key(MBEDTLS_ECP_DP_SECP256R1, mbedtls_pk_ec(key),
                            mbedtls_ctr_drbg_random, &drbg) != 0) {
        goto done;
    }

    char subject[64];
    snprintf(subject, sizeof subject, "CN=%s", sirena_net_device_name());
    uint8_t serial[8];
    esp_fill_random(serial, sizeof serial);
    serial[0] &= 0x7f;
    mbedtls_x509write_crt_set_version(&crt, MBEDTLS_X509_CRT_VERSION_3);
    mbedtls_x509write_crt_set_md_alg(&crt, MBEDTLS_MD_SHA256);
    mbedtls_x509write_crt_set_subject_key(&crt, &key);
    mbedtls_x509write_crt_set_issuer_key(&crt, &key);
    if (mbedtls_x509write_crt_set_serial_raw(&crt, serial, sizeof serial) != 0 ||
        mbedtls_x509write_crt_set_subject_name(&crt, subject) != 0 ||
        mbedtls_x509write_crt_set_issuer_name(&crt, subject) != 0 ||
        mbedtls_x509write_crt_set_validity(&crt, "20260101000000", "20460101000000") != 0 ||
        mbedtls_x509write_crt_set_basic_constraints(&crt, 0, -1) != 0) {
        goto done;
    }
    s_cert_len = keep_der(s_cert, sizeof s_cert,
                          mbedtls_x509write_crt_der(&crt, s_cert, sizeof s_cert,
                                                    mbedtls_ctr_drbg_random, &drbg));
    s_key_len = keep_der(s_key, sizeof s_key, mbedtls_pk_write_key_der(&key, s_key, sizeof s_key));
    if (s_cert_len == 0 || s_key_len == 0) {
        goto done;
    }
    uint8_t token[TOKEN_BYTES];
    random_bytes(NULL, token, sizeof token);
    to_hex(token, sizeof token, s_token);
    memset(token, 0, sizeof token);

    nvs_handle_t handle;
    err = nvs_open(NVS_NS, NVS_READWRITE, &handle);
    if (err == ESP_OK) {
        err = nvs_set_blob(handle, "cert", s_cert, s_cert_len);
        if (err == ESP_OK) err = nvs_set_blob(handle, "key", s_key, s_key_len);
        if (err == ESP_OK) err = nvs_set_str(handle, "token", s_token);
        if (err == ESP_OK) err = nvs_commit(handle);
        nvs_close(handle);
    }
    if (err == ESP_OK) {
        ESP_LOGI(TAG, "made a new media identity");
    }

done:
    mbedtls_x509write_crt_free(&crt);
    mbedtls_pk_free(&key);
    mbedtls_ctr_drbg_free(&drbg);
    mbedtls_entropy_free(&entropy);
    return err;
}

static bool load_identity(void)
{
    nvs_handle_t handle;
    if (nvs_open(NVS_NS, NVS_READONLY, &handle) != ESP_OK) {
        return false;
    }
    s_cert_len = sizeof s_cert;
    s_key_len = sizeof s_key;
    size_t token_len = sizeof s_token;
    bool ok = nvs_get_blob(handle, "cert", s_cert, &s_cert_len) == ESP_OK &&
              nvs_get_blob(handle, "key", s_key, &s_key_len) == ESP_OK &&
              nvs_get_str(handle, "token", s_token, &token_len) == ESP_OK &&
              token_len == sizeof s_token;
    nvs_close(handle);
    return ok;
}

size_t nino_media_key_json(char *json, size_t cap)
{
    if (!s_ready) {
        return 0;
    }
    int n = snprintf(json, cap,
                     "{\"media_port\":7777,\"media_token\":\"%s\",\"media_cert_sha256\":\"%s\",\"media_tls\":%s}",
                     s_token, s_cert_sha,
#ifdef NINO_MEDIA_TLS
                     "true"
#else
                     "false"
#endif
                     );
    return n > 0 && (size_t)n < cap ? (size_t)n : 0;
}

esp_err_t nino_media_key_start(void)
{
    if (s_ready) {
        return ESP_OK;
    }
    if (!load_identity()) {
        esp_err_t err = make_identity();
        if (err != ESP_OK) {
            ESP_LOGE(TAG, "media identity was not made: %s", esp_err_to_name(err));
            return err;
        }
    }
    uint8_t sha[32];
    mbedtls_sha256(s_cert, s_cert_len, sha, 0);
    to_hex(sha, sizeof sha, s_cert_sha);
    s_ready = true;
    sirena_net_set_app_key(nino_media_key_json);
    return ESP_OK;
}

void nino_media_key_cert(const uint8_t **der, size_t *len)
{
    *der = s_cert;
    *len = s_cert_len;
}

void nino_media_key_private(const uint8_t **der, size_t *len)
{
    *der = s_key;
    *len = s_key_len;
}

/* Constant time: the token must not leak through how long a refusal takes. */
bool nino_media_key_allows(httpd_req_t *req)
{
    if (!s_ready || req == NULL) {
        return false;
    }
    char header[96] = { 0 };
    if (httpd_req_get_hdr_value_str(req, "Authorization", header, sizeof header) != ESP_OK ||
        strncmp(header, "Bearer ", 7) != 0) {
        return false;
    }
    const char *given = header + 7;
    if (strlen(given) != TOKEN_BYTES * 2) {
        return false;
    }
    uint8_t diff = 0;
    for (size_t i = 0; i < TOKEN_BYTES * 2; i++) {
        diff |= (uint8_t)(given[i] ^ s_token[i]);
    }
    memset(header, 0, sizeof header);
    return diff == 0;
}
