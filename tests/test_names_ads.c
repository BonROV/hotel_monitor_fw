/* Derived names and ADS1115 arithmetic. */
#include "hh/ads_sched.h"
#include "hh/names.h"
#include "test_support.h"

static hh_config_t cfg;

void setUp(void)
{
    hh_test_load_defaults(&cfg);
}

void tearDown(void)
{
}

static void test_names_auto(void)
{
    const uint8_t mac[6] = {0x30, 0xed, 0xa0, 0xe1, 0x93, 0x47};
    hh_names_t n;
    char topic[160];

    TEST_ASSERT_EQUAL_INT(HH_OK, hh_names_resolve(&cfg, mac, &n));
    TEST_ASSERT_EQUAL_STRING("hotel_e19347", n.device_name);
    TEST_ASSERT_EQUAL_STRING("/hotel_e19347", n.ns);
    TEST_ASSERT_EQUAL_STRING("hotel_e19347", n.mqtt_root);
    TEST_ASSERT_EQUAL_STRING("hotel_e19347_30eda0e19347", n.client_id);
    TEST_ASSERT_EQUAL_STRING("hotel-e19347", n.hostname);
    TEST_ASSERT_EQUAL_STRING("hotel_e19347", n.node_name);

    TEST_ASSERT_GREATER_THAN(0, hh_names_ros_topic(&n, "status/j4_analog", topic, sizeof(topic)));
    TEST_ASSERT_EQUAL_STRING("/hotel_e19347/status/j4_analog", topic);
    TEST_ASSERT_GREATER_THAN(0, hh_names_ros_topic(&n, "/diagnostics", topic, sizeof(topic)));
    TEST_ASSERT_EQUAL_STRING("/diagnostics", topic);
    TEST_ASSERT_GREATER_THAN(0,
                             hh_names_mqtt_topic(&n, "j4_analog/ch0/state", topic, sizeof(topic)));
    TEST_ASSERT_EQUAL_STRING("hotel_e19347/j4_analog/ch0/state", topic);
    TEST_ASSERT_EQUAL_INT(-1, hh_names_ros_topic(&n, "status/j4_analog", topic, 10));
}

static void test_names_configured(void)
{
    const uint8_t mac[6] = {1, 2, 3, 4, 5, 6};
    hh_names_t n;
    hh_cfg_error_t err;

    TEST_ASSERT_EQUAL_INT(
        HH_OK,
        hh_test_overlay(&cfg, "device: {name: main_bottle, namespace: /herc/main_bottle}\n", &err));
    TEST_ASSERT_EQUAL_INT(HH_OK, hh_config_validate(&cfg, &err));
    TEST_ASSERT_EQUAL_INT(HH_OK, hh_names_resolve(&cfg, mac, &n));
    TEST_ASSERT_EQUAL_STRING("main_bottle", n.device_name);
    TEST_ASSERT_EQUAL_STRING("/herc/main_bottle", n.ns);
    TEST_ASSERT_EQUAL_STRING("herc/main_bottle", n.mqtt_root);
    TEST_ASSERT_EQUAL_STRING("main_bottle_010203040506", n.client_id); /* auto */
    TEST_ASSERT_EQUAL_STRING("main-bottle", n.hostname);
    TEST_ASSERT_EQUAL_STRING("main_bottle", n.node_name); /* auto = device name */
}

static void test_name_rules(void)
{
    TEST_ASSERT_TRUE(hh_name_is_segment("j4_analog"));
    TEST_ASSERT_FALSE(hh_name_is_segment("4j"));
    TEST_ASSERT_FALSE(hh_name_is_segment("a__b"));
    TEST_ASSERT_FALSE(hh_name_is_segment("Herc"));
    TEST_ASSERT_FALSE(hh_name_is_segment("a-b"));
    TEST_ASSERT_FALSE(hh_name_is_segment(""));
    TEST_ASSERT_TRUE(hh_name_is_topic("status/j4_analog", false));
    TEST_ASSERT_TRUE(hh_name_is_topic("/diagnostics", true));
    TEST_ASSERT_FALSE(hh_name_is_topic("/diagnostics", false));
    TEST_ASSERT_FALSE(hh_name_is_topic("status//x", false));
    TEST_ASSERT_FALSE(hh_name_is_topic("status/", false));
    TEST_ASSERT_FALSE(hh_name_is_topic("", false));
}

static void test_long_namespace_rejected_by_keyexpr_bound(void)
{
    hh_cfg_error_t err;
    char overlay[256];
    /* 58-char namespace keeps every topic under 120 but a 100-char one does not */
    snprintf(overlay, sizeof(overlay), "device: {namespace: /%s}\n",
             "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa");
    TEST_ASSERT_EQUAL_INT(HH_OK, hh_test_overlay(&cfg, overlay, &err));
    /* 62 + "/env/relative_humidity" (22) = 84 < 120: accepted */
    TEST_ASSERT_EQUAL_INT_MESSAGE(HH_OK, hh_config_validate(&cfg, &err), err.msg);
    TEST_ASSERT_NOT_EQUAL(HH_OK,
                          hh_test_overlay(&cfg,
                                          "device: {namespace: "
                                          "/aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa"
                                          "aaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaaa}\n",
                                          &err));
    TEST_ASSERT_NOT_NULL(strstr(err.msg, "longer")); /* exceeds the 63-char field */
}

static void test_ads_config_word(void)
{
    TEST_ASSERT_EQUAL_HEX16(0xC183, hh_ads_config_word(0, 6.144f, 128)); /* legacy value */
    TEST_ASSERT_EQUAL_HEX16(0xF183, hh_ads_config_word(3, 6.144f, 128));
    TEST_ASSERT_EQUAL_HEX16(0xC583, hh_ads_config_word(0, 2.048f, 128)); /* PGA code 2 */
    TEST_ASSERT_EQUAL_HEX16(0xC1E3, hh_ads_config_word(0, 6.144f, 860)); /* DR code 7 */
    TEST_ASSERT_TRUE(hh_ads_config_matches(0xC183, 0x4183)); /* OS cleared while converting */
    TEST_ASSERT_TRUE(hh_ads_config_matches(0xC183, 0xC183));
    TEST_ASSERT_FALSE(hh_ads_config_matches(0xC183, 0x8583)); /* power-on reset value */
}

static void test_ads_timing(void)
{
    TEST_ASSERT_EQUAL_UINT(9, hh_ads_tconv_ms(128));
    TEST_ASSERT_EQUAL_UINT(2, hh_ads_tconv_ms(860));
    TEST_ASSERT_EQUAL_UINT(138, hh_ads_tconv_ms(8));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_names_auto);
    RUN_TEST(test_names_configured);
    RUN_TEST(test_name_rules);
    RUN_TEST(test_long_namespace_rejected_by_keyexpr_bound);
    RUN_TEST(test_ads_config_word);
    RUN_TEST(test_ads_timing);
    return UNITY_END();
}
