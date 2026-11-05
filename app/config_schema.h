/* Private schema table shared by the YAML loader and emitter. */
#ifndef HH_CONFIG_SCHEMA_H
#define HH_CONFIG_SCHEMA_H

#include <stddef.h>
#include <stdint.h>

#include "hh/config.h"

typedef enum
{
    HH_F_BOOL,
    HH_F_U8,
    HH_F_U16,
    HH_F_U32,
    HH_F_F32,
    HH_F_STR,
    HH_F_ENUM,    /* stored as a C enum (int), names NULL-terminated */
    HH_F_SEQ_U8,  /* uint8_t array + uint8_t count */
    HH_F_SEQ_STR, /* char[n][size] + uint8_t count */
} hh_cfg_ftype_t;

typedef struct
{
    const char *path; /* dotted YAML path */
    hh_cfg_ftype_t type;
    uint16_t offset;       /* into hh_config_t */
    uint16_t size;         /* STR/ENUM: storage size; SEQ_STR: element size */
    uint16_t count_offset; /* SEQ_*: offset of the uint8_t count */
    uint8_t max_count;     /* SEQ_*: capacity */
    double min;            /* numeric types and SEQ_U8 elements */
    double max;
    const char *const *enum_names;
} hh_cfg_field_t;

extern const hh_cfg_field_t hh_cfg_fields[];
extern const size_t hh_cfg_field_count;

/* Linear lookup by exact path. Returns NULL when unknown; *index receives the table position. */
const hh_cfg_field_t *hh_cfg_find_field(const char *path, size_t *index);

#endif
