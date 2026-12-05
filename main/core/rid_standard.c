#include "rid_standard.h"
#include "rid_messages.h"  // 需要单消息编码函数声明

static const msg_builder_t gb42590_builders[] = {
    rid_encode_basic_id,
    rid_encode_location,
    rid_encode_system
};

static const msg_builder_t astm_builders[] = {
    rid_encode_basic_id,
    rid_encode_location,
    rid_encode_system,
    rid_encode_self_id,
    rid_encode_operator_id
};

const rid_standard_meta_t g_standard_meta[] = {
    {
        .standard = RID_STANDARD_GB42590,
        .protocol_version = 1,   // 0xF1
        .msg_count = 3,
        .builders = gb42590_builders
    },
    {
        .standard = RID_STANDARD_GB46750,
        .protocol_version = 0,
        .msg_count = 0,
        .builders = NULL
    },
    {
        .standard = RID_STANDARD_ASTM,
        .protocol_version = 2,   // 0xF2
        .msg_count = 5,
        .builders = astm_builders
    }
};

const rid_standard_meta_t* rid_get_standard_meta(rid_standard_t std) {
    for (int i = 0; i < 3; i++) {
        if (g_standard_meta[i].standard == std)
            return &g_standard_meta[i];
    }
    return NULL;
}