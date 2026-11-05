/* libyaml event-driven loader with overlay semantics onto hh_config_t. */
#include <errno.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include <yaml.h>

#include "config_schema.h"

#define MAX_DEPTH    8
#define SEG_MAX      40
#define SEQ_MAX      8
#define SEQ_ITEM_MAX HH_PREFIX_MAX

typedef struct
{
    hh_config_t *cfg;
    uint8_t *set_mask;    /* caller's accumulated mask, may be NULL */
    uint8_t doc_mask[32]; /* fields set by this document, for duplicate detection */
    hh_cfg_error_t *err;
    int depth; /* open mappings, root = 1 */
    char segs[MAX_DEPTH][SEG_MAX];
    bool have_key[MAX_DEPTH];
    bool in_seq;
    int n_items;
    char items[SEQ_MAX][SEQ_ITEM_MAX];
    int documents;
} loader_t;

static hh_err_t set_err(loader_t *ld, const yaml_mark_t *mark, const char *path, const char *msg)
{
    if (ld->err != NULL)
    {
        ld->err->line = mark != NULL ? (int)mark->line + 1 : 0;
        ld->err->col = mark != NULL ? (int)mark->column + 1 : 0;
        snprintf(ld->err->path, sizeof(ld->err->path), "%s", path != NULL ? path : "");
        snprintf(ld->err->msg, sizeof(ld->err->msg), "%s", msg);
    }
    return HH_ERR_INVALID;
}

static void build_path(const loader_t *ld, char *out, size_t cap)
{
    size_t n = 0;
    out[0] = '\0';
    for (int i = 0; i < ld->depth; i++)
    {
        int w = snprintf(out + n, cap - n, "%s%s", i > 0 ? "." : "", ld->segs[i]);
        if (w < 0 || (size_t)w >= cap - n)
        {
            break;
        }
        n += (size_t)w;
    }
}

static void *field_ptr(loader_t *ld, const hh_cfg_field_t *f)
{
    return (uint8_t *)ld->cfg + f->offset;
}

static bool parse_u32(const char *s, uint32_t *out)
{
    char *end = NULL;
    unsigned long long v;
    if (s[0] == '\0' || s[0] == '-' || s[0] == '+')
    {
        return false;
    }
    errno = 0;
    v = strtoull(s, &end, 0);
    if (errno != 0 || *end != '\0' || v > 0xFFFFFFFFull)
    {
        return false;
    }
    *out = (uint32_t)v;
    return true;
}

static hh_err_t assign_scalar(loader_t *ld, const hh_cfg_field_t *f, size_t index, const char *val,
                              bool plain, const yaml_mark_t *mark)
{
    void *dst = field_ptr(ld, f);

    if (f->type != HH_F_STR && plain && val[0] == '\0')
    {
        return set_err(ld, mark, f->path, "missing value");
    }

    switch (f->type)
    {
        case HH_F_BOOL:
            if (strcmp(val, "true") == 0)
            {
                *(bool *)dst = true;
            }
            else if (strcmp(val, "false") == 0)
            {
                *(bool *)dst = false;
            }
            else
            {
                return set_err(ld, mark, f->path, "expected true or false");
            }
            break;

        case HH_F_U8:
        case HH_F_U16:
        case HH_F_U32:
        {
            uint32_t v;
            if (!parse_u32(val, &v))
            {
                return set_err(ld, mark, f->path, "expected a non-negative integer");
            }
            if ((double)v < f->min || (double)v > f->max)
            {
                char msg[96];
                snprintf(msg, sizeof(msg), "out of range %.0f..%.0f", f->min, f->max);
                return set_err(ld, mark, f->path, msg);
            }
            if (f->type == HH_F_U8)
            {
                *(uint8_t *)dst = (uint8_t)v;
            }
            else if (f->type == HH_F_U16)
            {
                *(uint16_t *)dst = (uint16_t)v;
            }
            else
            {
                *(uint32_t *)dst = v;
            }
            break;
        }

        case HH_F_F32:
        {
            char *end = NULL;
            double d = strtod(val, &end);
            if (end == val || *end != '\0' || !isfinite(d))
            {
                return set_err(ld, mark, f->path, "expected a finite number");
            }
            if (d < f->min - 1e-9 || d > f->max + 1e-9)
            {
                char msg[96];
                snprintf(msg, sizeof(msg), "out of range %g..%g", f->min, f->max);
                return set_err(ld, mark, f->path, msg);
            }
            *(float *)dst = (float)d;
            break;
        }

        case HH_F_STR:
        {
            size_t n = strlen(val);
            if (n >= f->size)
            {
                char msg[64];
                snprintf(msg, sizeof(msg), "string longer than %u characters",
                         (unsigned)(f->size - 1));
                return set_err(ld, mark, f->path, msg);
            }
            memcpy(dst, val, n + 1);
            break;
        }

        case HH_F_ENUM:
        {
            int i = 0;
            for (; f->enum_names[i] != NULL; i++)
            {
                if (strcmp(f->enum_names[i], val) == 0)
                {
                    break;
                }
            }
            if (f->enum_names[i] == NULL)
            {
                char msg[128];
                int n = snprintf(msg, sizeof(msg), "expected one of:");
                for (int k = 0; f->enum_names[k] != NULL && n > 0 && (size_t)n < sizeof(msg); k++)
                {
                    n += snprintf(msg + n, sizeof(msg) - (size_t)n, " %s", f->enum_names[k]);
                }
                return set_err(ld, mark, f->path, msg);
            }
            *(int *)dst = i;
            break;
        }

        default:
            return set_err(ld, mark, f->path, "expected a sequence");
    }

    ld->doc_mask[index / 8] |= (uint8_t)(1u << (index % 8));
    if (ld->set_mask != NULL)
    {
        ld->set_mask[index / 8] |= (uint8_t)(1u << (index % 8));
    }
    return HH_OK;
}

static hh_err_t assign_sequence(loader_t *ld, const hh_cfg_field_t *f, size_t index,
                                const yaml_mark_t *mark)
{
    uint8_t *count = (uint8_t *)ld->cfg + f->count_offset;

    if (f->type != HH_F_SEQ_U8 && f->type != HH_F_SEQ_STR)
    {
        return set_err(ld, mark, f->path, "expected a scalar, got a sequence");
    }
    if (ld->n_items > f->max_count)
    {
        char msg[64];
        snprintf(msg, sizeof(msg), "at most %u items", (unsigned)f->max_count);
        return set_err(ld, mark, f->path, msg);
    }
    for (int i = 0; i < ld->n_items; i++)
    {
        if (f->type == HH_F_SEQ_U8)
        {
            uint32_t v;
            if (!parse_u32(ld->items[i], &v) || (double)v < f->min || (double)v > f->max)
            {
                return set_err(ld, mark, f->path, "sequence items must be integers in range");
            }
            ((uint8_t *)field_ptr(ld, f))[i] = (uint8_t)v;
        }
        else
        {
            size_t n = strlen(ld->items[i]);
            if (n >= f->size)
            {
                return set_err(ld, mark, f->path, "sequence item too long");
            }
            memcpy((uint8_t *)field_ptr(ld, f) + (size_t)i * f->size, ld->items[i], n + 1);
        }
    }
    *count = (uint8_t)ld->n_items;

    ld->doc_mask[index / 8] |= (uint8_t)(1u << (index % 8));
    if (ld->set_mask != NULL)
    {
        ld->set_mask[index / 8] |= (uint8_t)(1u << (index % 8));
    }
    return HH_OK;
}

static hh_err_t lookup(loader_t *ld, const yaml_mark_t *mark, const hh_cfg_field_t **f,
                       size_t *index)
{
    char path[96];
    build_path(ld, path, sizeof(path));
    *f = hh_cfg_find_field(path, index);
    if (*f == NULL)
    {
        return set_err(ld, mark, path, "unknown key");
    }
    if (ld->doc_mask[*index / 8] & (uint8_t)(1u << (*index % 8)))
    {
        return set_err(ld, mark, path, "duplicate key");
    }
    return HH_OK;
}

static hh_err_t handle_event(loader_t *ld, const yaml_event_t *ev)
{
    const yaml_mark_t *mark = &ev->start_mark;
    const hh_cfg_field_t *f;
    size_t index;
    hh_err_t rc;

    switch (ev->type)
    {
        case YAML_STREAM_START_EVENT:
        case YAML_STREAM_END_EVENT:
        case YAML_DOCUMENT_END_EVENT:
            return HH_OK;

        case YAML_DOCUMENT_START_EVENT:
            if (++ld->documents > 1)
            {
                return set_err(ld, mark, "", "only one YAML document is allowed");
            }
            return HH_OK;

        case YAML_ALIAS_EVENT:
            return set_err(ld, mark, "", "anchors and aliases are not allowed");

        case YAML_MAPPING_START_EVENT:
            if (ev->data.mapping_start.anchor != NULL || ev->data.mapping_start.tag != NULL)
            {
                return set_err(ld, mark, "", "anchors and tags are not allowed");
            }
            if (ld->in_seq)
            {
                return set_err(ld, mark, "", "mappings inside sequences are not allowed");
            }
            if (ld->depth > 0 && !ld->have_key[ld->depth - 1])
            {
                return set_err(ld, mark, "", "complex keys are not allowed");
            }
            if (ld->depth >= MAX_DEPTH)
            {
                return set_err(ld, mark, "", "nesting deeper than 8 levels");
            }
            ld->have_key[ld->depth] = false;
            ld->depth++;
            return HH_OK;

        case YAML_MAPPING_END_EVENT:
            ld->depth--;
            if (ld->depth > 0)
            {
                ld->have_key[ld->depth - 1] = false;
            }
            return HH_OK;

        case YAML_SEQUENCE_START_EVENT:
            if (ev->data.sequence_start.anchor != NULL || ev->data.sequence_start.tag != NULL)
            {
                return set_err(ld, mark, "", "anchors and tags are not allowed");
            }
            if (ld->depth == 0 || !ld->have_key[ld->depth - 1] || ld->in_seq)
            {
                return set_err(ld, mark, "", "sequence in an unexpected place");
            }
            ld->in_seq = true;
            ld->n_items = 0;
            return HH_OK;

        case YAML_SEQUENCE_END_EVENT:
            ld->in_seq = false;
            if ((rc = lookup(ld, mark, &f, &index)) != HH_OK)
            {
                return rc;
            }
            rc = assign_sequence(ld, f, index, mark);
            ld->have_key[ld->depth - 1] = false;
            return rc;

        case YAML_SCALAR_EVENT:
        {
            const char *val = (const char *)ev->data.scalar.value;
            bool plain = ev->data.scalar.style == YAML_PLAIN_SCALAR_STYLE;
            if (ev->data.scalar.anchor != NULL || ev->data.scalar.tag != NULL)
            {
                return set_err(ld, mark, "", "anchors and tags are not allowed");
            }
            if (ld->depth == 0)
            {
                return set_err(ld, mark, "", "document root must be a mapping");
            }
            if (ld->in_seq)
            {
                if (ld->n_items >= SEQ_MAX)
                {
                    return set_err(ld, mark, "", "too many sequence items");
                }
                if (ev->data.scalar.length >= SEQ_ITEM_MAX)
                {
                    return set_err(ld, mark, "", "sequence item too long");
                }
                memcpy(ld->items[ld->n_items], val, ev->data.scalar.length + 1);
                ld->n_items++;
                return HH_OK;
            }
            if (!ld->have_key[ld->depth - 1])
            {
                if (ev->data.scalar.length == 0 || ev->data.scalar.length >= SEG_MAX)
                {
                    return set_err(ld, mark, "", "key is empty or too long");
                }
                memcpy(ld->segs[ld->depth - 1], val, ev->data.scalar.length + 1);
                ld->have_key[ld->depth - 1] = true;
                return HH_OK;
            }
            if ((rc = lookup(ld, mark, &f, &index)) != HH_OK)
            {
                return rc;
            }
            rc = assign_scalar(ld, f, index, val, plain, mark);
            ld->have_key[ld->depth - 1] = false;
            return rc;
        }

        default:
            return set_err(ld, mark, "", "unexpected YAML event");
    }
}

hh_err_t hh_config_load_yaml(hh_config_t *cfg, const char *text, size_t len, uint8_t *set_mask,
                             hh_cfg_error_t *err)
{
    yaml_parser_t parser;
    yaml_event_t event;
    loader_t ld;
    hh_err_t rc = HH_OK;

    memset(&ld, 0, sizeof(ld));
    ld.cfg = cfg;
    ld.set_mask = set_mask;
    ld.err = err;

    if (len > HH_CFG_PARSE_MAX)
    {
        return set_err(&ld, NULL, "", "configuration text exceeds the size limit");
    }
    if (!yaml_parser_initialize(&parser))
    {
        return set_err(&ld, NULL, "", "yaml parser initialisation failed");
    }
    yaml_parser_set_input_string(&parser, (const unsigned char *)text, len);

    for (;;)
    {
        if (!yaml_parser_parse(&parser, &event))
        {
            char msg[128];
            snprintf(msg, sizeof(msg), "yaml syntax: %s",
                     parser.problem != NULL ? parser.problem : "parse error");
            rc = set_err(&ld, &parser.problem_mark, "", msg);
            break;
        }
        yaml_event_type_t type = event.type;
        rc = handle_event(&ld, &event);
        yaml_event_delete(&event);
        if (rc != HH_OK || type == YAML_STREAM_END_EVENT)
        {
            break;
        }
    }

    yaml_parser_delete(&parser);
    return rc;
}
