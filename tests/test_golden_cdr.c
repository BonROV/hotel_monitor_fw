// picoserdes (Micro-CDR) output must equal rclpy's serialize_message() byte for byte.
//
// Golden files: tests/golden/*.bin, written by tools/docker/golden_cdr.py inside the Lyrical
// container. Fast-CDR leaves CDR alignment padding uninitialised, so the golden files contain
// whatever was in rclpy's buffer at those positions. Micro-CDR never writes padding either; we
// therefore serialize twice, into a 0x00-filled and a 0xFF-filled buffer, and treat the bytes that
// differ as padding (don't-care). Every other byte, and the total length, must match the golden
// file exactly.
//
// ps_serialize() discards the ucdr error flag, so the ps_ser_<T> functions are called directly and
// writer.error is checked. rstring fields are never NULL (a NULL rstring serializes as an empty
// string).
#include <stdio.h>
#include <string.h>

#include "picoserdes.h"
#include "unity.h"

#define MAX_MSG 256

void setUp(void)
{
}
void tearDown(void)
{
}

static size_t read_golden(const char *name, uint8_t *out, size_t cap)
{
    char path[512];
    snprintf(path, sizeof path, "%s/%s.bin", HH_ROS_GOLDEN_DIR, name);
    FILE *f = fopen(path, "rb");
    TEST_ASSERT_NOT_NULL_MESSAGE(f, path);
    size_t n = fread(out, 1, cap, f);
    fclose(f);
    TEST_ASSERT_TRUE_MESSAGE(n > 0 && n < cap, "golden file empty or larger than MAX_MSG");
    return n;
}

typedef bool (*ser_fn_t)(ucdrBuffer *writer, void *msg);

// Serialize `msg` with the 4-byte little-endian CDR encapsulation header 00 01 00 00 into `out`
// (pre-filled with `fill`). Returns the total length including the header.
static size_t serialize_with_fill(ser_fn_t fn, void *msg, uint8_t fill, uint8_t *out, size_t cap)
{
    memset(out, fill, cap);
    out[0] = 0x00;
    out[1] = 0x01;
    out[2] = 0x00;
    out[3] = 0x00;
    ucdrBuffer writer;
    memset(&writer, 0, sizeof writer);
    ucdr_init_buffer(&writer, out + 4, (size_t)(cap - 4));
    bool ok = fn(&writer, msg);
    TEST_ASSERT_TRUE_MESSAGE(ok, "ps_ser_ returned false");
    TEST_ASSERT_FALSE_MESSAGE(writer.error, "ucdr writer.error set");
    return ucdr_buffer_length(&writer) + 4;
}

// Compare against the golden file; returns the number of padding bytes that were skipped.
static size_t check_against_golden(const char *name, ser_fn_t fn, void *msg)
{
    uint8_t golden[MAX_MSG], a[MAX_MSG], b[MAX_MSG];
    size_t glen = read_golden(name, golden, sizeof golden);
    size_t alen = serialize_with_fill(fn, msg, 0x00, a, sizeof a);
    size_t blen = serialize_with_fill(fn, msg, 0xFF, b, sizeof b);
    TEST_ASSERT_EQUAL_size_t_MESSAGE(alen, blen, "length depends on buffer fill");
    TEST_ASSERT_EQUAL_size_t_MESSAGE(glen, alen, "serialized length differs from golden");
    size_t padding = 0;
    for (size_t i = 0; i < glen; i++)
    {
        if (a[i] != b[i])
        {
            padding++; // Micro-CDR did not write this byte: CDR alignment padding, don't-care
            continue;
        }
        if (a[i] != golden[i])
        {
            char m[96];
            snprintf(m, sizeof m, "%s: byte %zu is 0x%02x, golden has 0x%02x", name, i, a[i],
                     golden[i]);
            TEST_FAIL_MESSAGE(m);
        }
    }
    return padding;
}

// Shared header: stamp 1700000000.5 s, empty frame_id (mirrors tools/docker/golden_cdr.py).
static ros_Header make_header(char *frame_id)
{
    ros_Header h;
    h.stamp.sec = 1700000000;
    h.stamp.nanosec = 500000000u;
    h.frame_id = frame_id;
    return h;
}

static void test_color_rgba(void)
{
    ros_ColorRGBA c = {0.0f, 0.0f, 0.0f, 0.2f};
    size_t pad = check_against_golden("color_rgba", (ser_fn_t)ps_ser_ros_ColorRGBA, &c);
    TEST_ASSERT_EQUAL_size_t(0, pad); // no padding in 4 floats
}

static void test_raw_analog_array(void)
{
    char frame[] = "";
    ros_RawAnalog ch[2] = {
        {.channel_id = 0, .type = 0, .scale = 6.144f, .proportional_value = 0.1627807f},
        {.channel_id = 3, .type = 0, .scale = 6.144f, .proportional_value = -0.00012207f},
    };
    ros_RawAnalogArray m;
    m.header = make_header(frame);
    m.analogs.data = ch;
    m.analogs.n_elements = 2;
    m.analogs.n_deserialized = 0;
    size_t pad = check_against_golden("raw_analog_array", (ser_fn_t)ps_ser_ros_RawAnalogArray, &m);
    TEST_ASSERT_EQUAL_size_t(3 + 2 * 3,
                             pad); // 3 after the empty frame_id, 3 after each uint8 `type`

    // round trip through picoserdes' decoder with a bounded sequence
    uint8_t golden[MAX_MSG];
    size_t glen = read_golden("raw_analog_array", golden, sizeof golden);
    ros_RawAnalog rx[4];
    ros_RawAnalogArray d;
    memset(&d, 0, sizeof d);
    d.analogs.data = rx;
    d.analogs.n_elements = 4;
    ucdrBuffer reader;
    memset(&reader, 0, sizeof reader);
    ucdr_init_buffer(&reader, golden + 4, glen - 4);
    TEST_ASSERT_TRUE(ps_des_ros_RawAnalogArray(&reader, &d));
    TEST_ASSERT_EQUAL_UINT32(2, d.analogs.n_deserialized);
    TEST_ASSERT_EQUAL_INT32(1700000000, d.header.stamp.sec);
    TEST_ASSERT_EQUAL_UINT32(500000000u, d.header.stamp.nanosec);
    TEST_ASSERT_EQUAL_STRING("", d.header.frame_id);
    TEST_ASSERT_EQUAL_INT32(3, rx[1].channel_id);
    TEST_ASSERT_EQUAL_FLOAT(6.144f, rx[1].scale);
    TEST_ASSERT_EQUAL_FLOAT(-0.00012207f, rx[1].proportional_value);
}

static void test_raw_digital_array(void)
{
    char frame[] = "";
    ros_RawDigital ch[2] = {{.channel_id = 0, .state = true}, {.channel_id = 1, .state = false}};
    ros_RawDigitalArray m;
    m.header = make_header(frame);
    m.digitals.data = ch;
    m.digitals.n_elements = 2;
    m.digitals.n_deserialized = 0;
    size_t pad =
        check_against_golden("raw_digital_array", (ser_fn_t)ps_ser_ros_RawDigitalArray, &m);
    TEST_ASSERT_EQUAL_size_t(
        3 + 3, pad); // 3 after the empty frame_id; bool of entry 0 is followed by 3 padding bytes
}

static void test_raw_packet(void)
{
    char frame[] = "";
    uint8_t bytes[] = {0x42, 0x47, 0x46, 0x0D, 0x0A};
    ros_RawPacket m;
    m.header = make_header(frame);
    m.data.data = bytes;
    m.data.n_elements = 5;
    m.data.n_deserialized = 0;
    size_t pad = check_against_golden("raw_packet", (ser_fn_t)ps_ser_ros_RawPacket, &m);
    TEST_ASSERT_EQUAL_size_t(3, pad); // 3 after the empty frame_id
}

static void test_temperature(void)
{
    char frame[] = "";
    ros_Temperature m;
    m.header = make_header(frame);
    m.temperature = 29.41;
    m.variance = 0.0;
    size_t pad = check_against_golden("temperature", (ser_fn_t)ps_ser_ros_Temperature, &m);
    // 8 (stamp) + 4 (len) + 1 ("") = 13 data bytes, double aligned to 8 -> 3 padding bytes
    TEST_ASSERT_EQUAL_size_t(3,
                             pad); // 3 after the empty frame_id aligns the double; variance follows
}

static void test_diagnostic_array(void)
{
    char frame[] = "";
    char k[] = "present", v[] = "true";
    char name[] = "hotel_e19347: adc 0x48", msg[] = "ok", hw[] = "hotel_e19347";
    ros_KeyValue kv[1] = {{.key = k, .value = v}};
    ros_DiagnosticStatus st[1];
    st[0].level = 0;
    st[0].name = name;
    st[0].message = msg;
    st[0].hardware_id = hw;
    st[0].values.data = kv;
    st[0].values.n_elements = 1;
    st[0].values.n_deserialized = 0;
    ros_DiagnosticArray m;
    m.header = make_header(frame);
    m.status.data = st;
    m.status.n_elements = 1;
    m.status.n_deserialized = 0;
    size_t pad = check_against_golden("diagnostic_array", (ser_fn_t)ps_ser_ros_DiagnosticArray, &m);
    TEST_ASSERT_TRUE(pad > 0 && pad < 16);
}

static void test_type_names_and_hashes_match_generated_tables(void)
{
    TEST_ASSERT_EQUAL_STRING("io_interfaces::msg::dds_::RawAnalogArray",
                             ROSTYPE_NAME(ros_RawAnalogArray));
    TEST_ASSERT_EQUAL_STRING("89aeaa9ab4c2ae4fb9d9e8ff0a72e668d7fe310b98875c7e07c7b4a1a2b40b49",
                             ROSTYPE_HASH(ros_RawAnalogArray));
    TEST_ASSERT_EQUAL_STRING("std_msgs::msg::dds_::ColorRGBA", ROSTYPE_NAME(ros_ColorRGBA));
    TEST_ASSERT_EQUAL_size_t(64, strlen(ROSTYPE_HASH(ros_ColorRGBA)));
}

static void test_serializer_reports_buffer_overflow(void)
{
    char frame[] = "";
    ros_RawAnalog ch[2] = {{0, 0, 6.144f, 0.1f}, {1, 0, 6.144f, 0.2f}};
    ros_RawAnalogArray m;
    m.header = make_header(frame);
    m.analogs.data = ch;
    m.analogs.n_elements = 2;
    m.analogs.n_deserialized = 0;
    uint8_t small[40];
    ucdrBuffer writer;
    memset(&writer, 0, sizeof writer);
    ucdr_init_buffer(&writer, small, sizeof small);
    bool ok = ps_ser_ros_RawAnalogArray(&writer, &m);
    TEST_ASSERT_TRUE(!ok ||
                     writer.error); // ps_serialize() would have silently returned a truncated size
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_color_rgba);
    RUN_TEST(test_raw_analog_array);
    RUN_TEST(test_raw_digital_array);
    RUN_TEST(test_raw_packet);
    RUN_TEST(test_temperature);
    RUN_TEST(test_diagnostic_array);
    RUN_TEST(test_type_names_and_hashes_match_generated_tables);
    RUN_TEST(test_serializer_reports_buffer_overflow);
    return UNITY_END();
}
