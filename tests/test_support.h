/* Shared helpers for host tests. */
#ifndef HH_TEST_SUPPORT_H
#define HH_TEST_SUPPORT_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "hh/config.h"
#include "unity.h"

#ifndef HH_CONFIG_DIR
#error "HH_CONFIG_DIR must point at the repository config/ directory"
#endif

/* Read config/<name> into a static buffer; fails the test when missing. */
static inline const char *hh_test_read_config(const char *name, size_t *len)
{
    static char buf[HH_CFG_PARSE_MAX + 1];
    char path[512];
    snprintf(path, sizeof(path), "%s/%s", HH_CONFIG_DIR, name);
    FILE *f = fopen(path, "rb");
    TEST_ASSERT_NOT_NULL_MESSAGE(f, path);
    size_t n = fread(buf, 1, HH_CFG_PARSE_MAX, f);
    fclose(f);
    buf[n] = '\0';
    *len = n;
    return buf;
}

/* Load the embedded defaults onto a zeroed configuration and assert completeness. */
static inline void hh_test_load_defaults(hh_config_t *cfg)
{
    size_t len;
    const char *text = hh_test_read_config("default.yaml", &len);
    uint8_t mask[32] = {0};
    hh_cfg_error_t err;
    const char *missing = NULL;

    memset(cfg, 0, sizeof(*cfg));
    hh_config_apply_fixed(cfg);
    hh_err_t rc = hh_config_load_yaml(cfg, text, len, mask, &err);
    if (rc != HH_OK)
    {
        printf("default.yaml %d:%d %s: %s\n", err.line, err.col, err.path, err.msg);
    }
    TEST_ASSERT_EQUAL_INT(HH_OK, rc);
    TEST_ASSERT_TRUE_MESSAGE(hh_config_mask_complete(mask, &missing), missing ? missing : "");
}

/* Load `text` as an overlay and return the error for inspection. */
static inline hh_err_t hh_test_overlay(hh_config_t *cfg, const char *text, hh_cfg_error_t *err)
{
    return hh_config_load_yaml(cfg, text, strlen(text), NULL, err);
}

#endif
