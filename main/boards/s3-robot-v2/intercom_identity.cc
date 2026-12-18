#include <esp_https_server.h>
#include <esp_random.h>
#include <mbedtls/ecp.h>
#include <mbedtls/pk.h>
#include <mbedtls/x509_crt.h>
#include <nvs.h>
#include <cstring>

namespace {
struct Identity {
    uint16_t cert_size, key_size;
    unsigned char cert[512], key[192];
};
// httpd_ssl_start can retain pointers; keep storage alive until shutdown.
Identity identity{};
int Random(void*, unsigned char* output, size_t size) {
    esp_fill_random(output, size);  // Web server starts after Wi-Fi initialization.
    return 0;
}
bool Generate() {
    mbedtls_pk_context key;
    mbedtls_x509write_cert cert;
    mbedtls_pk_init(&key);
    mbedtls_x509write_crt_init(&cert);
    unsigned char serial[16];
    Random(nullptr, serial, sizeof(serial));
    serial[0] = (serial[0] & 0x7f) | 1;
    bool ok = !mbedtls_pk_setup(&key, mbedtls_pk_info_from_type(MBEDTLS_PK_ECKEY)) &&
              !mbedtls_ecp_gen_key(MBEDTLS_ECP_DP_SECP256R1, mbedtls_pk_ec(key), Random, nullptr);
    mbedtls_x509write_crt_set_subject_key(&cert, &key);
    mbedtls_x509write_crt_set_issuer_key(&cert, &key);
    mbedtls_x509write_crt_set_md_alg(&cert, MBEDTLS_MD_SHA256);
    ok = ok && !mbedtls_x509write_crt_set_subject_name(&cert, "CN=s3-robot-v2.local") &&
         !mbedtls_x509write_crt_set_issuer_name(&cert, "CN=s3-robot-v2.local") &&
         !mbedtls_x509write_crt_set_serial_raw(&cert, serial, sizeof(serial)) &&
         !mbedtls_x509write_crt_set_validity(&cert, "20260101000000", "20460101000000");
    int c = ok ? mbedtls_x509write_crt_der(&cert, identity.cert, sizeof(identity.cert), Random, nullptr) : -1;
    int k = ok ? mbedtls_pk_write_key_der(&key, identity.key, sizeof(identity.key)) : -1;
    mbedtls_x509write_crt_free(&cert);
    mbedtls_pk_free(&key);
    if (c <= 0 || k <= 0) return false;
    memmove(identity.cert, identity.cert + sizeof(identity.cert) - c, c);
    memmove(identity.key, identity.key + sizeof(identity.key) - k, k);
    identity.cert_size = c;
    identity.key_size = k;
    return true;
}
}

bool ConfigureRobotIntercomIdentity(httpd_ssl_config_t& config) {
    nvs_handle_t handle;
    if (nvs_open("intercom_tls", NVS_READWRITE, &handle) != ESP_OK) return false;
    size_t n = sizeof(identity);
    auto err = nvs_get_blob(handle, "identity_v1", &identity, &n);
    if (err == ESP_ERR_NVS_NOT_FOUND && Generate()) {
        err = nvs_set_blob(handle, "identity_v1", &identity, sizeof(identity));
        if (err == ESP_OK) err = nvs_commit(handle);
    }
    nvs_close(handle);
    if (err != ESP_OK || n != sizeof(identity) || !identity.key_size || !identity.cert_size ||
        identity.key_size > sizeof(identity.key) || identity.cert_size > sizeof(identity.cert)) return false;
    config.servercert = identity.cert;
    config.servercert_len = identity.cert_size;
    config.prvtkey_pem = identity.key;
    config.prvtkey_len = identity.key_size;
    return true;
}
