#include "core/node.hpp"

#include <cmath>
#include <cstring>

namespace globalnav {

namespace {

constexpr bool classic_tao = true;

constexpr uint8_t prio_timesync = 2;   // high priority so GlobalTimeSync jitter stays minimal
constexpr uint8_t prio_gnss_fix = 8;   // standard GNSS fix priority
constexpr uint8_t prio_gnss_aux = 20;  // low priority auxiliary DOP info

// Clamp finite values into IEEE 754 float16 range ([-65504, 65504]); out-of-range -> NaN.
float clamp_f16(float v)
{
    if (!std::isfinite(v) || v > 65504.0f || v < -65504.0f) {
        return std::nanf("");
    }
    return v;
}

float var_f16(float sigma)
{
    if (!std::isfinite(sigma) || sigma < 0.0f) return std::nanf("");
    return clamp_f16(sigma * sigma);
}

void copy_bytes(uint8_t* dst, uint8_t& out_len, size_t max_len, const char* src)
{
    size_t n = std::strlen(src);
    if (n > max_len) n = max_len;
    std::memcpy(dst, src, n);
    out_len = static_cast<uint8_t>(n);
}

uint16_t encode_vendor_status(const NodeStatusInput& s, bool timesync_synced)
{
    uint16_t code = static_cast<uint16_t>(s.sats_used & 0x3FU);
    code |= static_cast<uint16_t>((static_cast<uint8_t>(s.fix_status) & 0x03U) << 6);
    if (s.gnss_configured) code |= static_cast<uint16_t>(1U << 8);
    if (s.pps_locked)      code |= static_cast<uint16_t>(1U << 9);
    if (timesync_synced)   code |= static_cast<uint16_t>(1U << 10);
    if (s.rtcm_active)     code |= static_cast<uint16_t>(1U << 11);
    if (s.can_errors)      code |= static_cast<uint16_t>(1U << 12);
    if (s.prev_fault)      code |= static_cast<uint16_t>(1U << 13);
    return code;
}

}  // namespace

uint32_t GnssNode::next_random_(void* user)
{
    auto* self = static_cast<GnssNode*>(user);
    // xorshift32
    uint32_t x = self->rng_state_;
    if (x == 0) x = 0xA5A55A5AU;
    x ^= x << 13;
    x ^= x >> 17;
    x ^= x << 5;
    self->rng_state_ = x;
    return x;
}

bool GnssNode::init(Config& config, hal::FlashStorage* flash, const NodeIdentity& identity,
                    uint8_t initial_node_id, uint32_t random_seed, uint64_t now_us)
{
    config_ = &config;
    flash_ = flash;
    rng_state_ = (random_seed != 0) ? random_seed : 0x6D2B79F5U;
    now_us_ = now_us;
    restart_ = RestartAction::none;
    update_req_ = FirmwareUpdateRequest{};
    clock_.reset();

    std::memset(&services_, 0, sizeof(services_));
    services_.info.status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_WARNING;
    services_.info.status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_INITIALIZATION;
    services_.info.software_version.major = identity.sw_version_major;
    services_.info.software_version.minor = identity.sw_version_minor;
    services_.info.software_version.optional_field_flags =
        UAVCAN_PROTOCOL_SOFTWAREVERSION_OPTIONAL_FIELD_FLAG_VCS_COMMIT |
        UAVCAN_PROTOCOL_SOFTWAREVERSION_OPTIONAL_FIELD_FLAG_IMAGE_CRC;
    services_.info.software_version.vcs_commit = identity.vcs_commit;
    services_.info.software_version.image_crc = identity.image_crc;
    services_.info.hardware_version.major = identity.hw_version_major;
    services_.info.hardware_version.minor = identity.hw_version_minor;
    std::memcpy(services_.info.hardware_version.unique_id, identity.unique_id,
                sizeof(services_.info.hardware_version.unique_id));
    copy_bytes(services_.info.name.data, services_.info.name.len,
               sizeof(services_.info.name.data), identity.name);

    services_.status_period_ms = 1000;
    services_.preferred_node_id = 0;
    services_.random = next_random_;
    services_.random_user = this;

    const dc_subscription_t sub_list[8] = {
        DC_SERVICES_SUBSCRIPTIONS(&services_),
        {DC_TRANSFER_MESSAGE, UAVCAN_EQUIPMENT_GNSS_RTCMSTREAM_ID,
         UAVCAN_EQUIPMENT_GNSS_RTCMSTREAM_CRC_SEED, UAVCAN_EQUIPMENT_GNSS_RTCMSTREAM_MAX_SIZE,
         2, on_rtcm_, this},
        {DC_TRANSFER_MESSAGE, UAVCAN_PROTOCOL_GLOBALTIMESYNC_ID,
         UAVCAN_PROTOCOL_GLOBALTIMESYNC_CRC_SEED, UAVCAN_PROTOCOL_GLOBALTIMESYNC_MAX_SIZE,
         2, on_timesync_, this},
        {DC_TRANSFER_REQUEST, UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_ID,
         UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_CRC_SEED, UAVCAN_PROTOCOL_PARAM_GETSET_REQUEST_MAX_SIZE,
         2, on_param_getset_, this},
        {DC_TRANSFER_REQUEST, UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_ID,
         UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_CRC_SEED, UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_MAX_SIZE,
         2, on_param_opcode_, this},
        {DC_TRANSFER_REQUEST, UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_ID,
         UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_CRC_SEED, UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAX_SIZE,
         2, on_restart_, this},
        {DC_TRANSFER_REQUEST, UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_ID,
         UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_CRC_SEED,
         UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_REQUEST_MAX_SIZE,
         1, on_begin_update_, this},
    };
    std::memcpy(subs_, sub_list, sizeof(subs_));

    dc_node_config_t cfg{};
    cfg.node_id = initial_node_id;
    cfg.interfaces = 1;
    cfg.tx_capacity = tx_capacity;
    cfg.tid_slots = 12;
    cfg.subscriptions = subs_;
    cfg.subscription_count = sizeof(subs_) / sizeof(subs_[0]);

    if (dc_node_arena_size(&cfg) > sizeof(arena_)) {
        return false;
    }
    if (dc_node_init(&node_, &cfg, arena_, sizeof(arena_)) != 0) {
        return false;
    }
    dc_services_init(&services_, &node_, now_us);
    return true;
}

void GnssNode::receive(uint32_t can_id, const uint8_t* data, size_t len, uint64_t rx_mono_us)
{
    now_us_ = rx_mono_us;
    last_rx_mono_us_ = rx_mono_us;

    dc_frame_t frame{};
    frame.id = can_id & 0x1FFFFFFFU;
    frame.len = static_cast<uint8_t>(len > 8U ? 8U : len);
    frame.iface = 0;
    frame.flags = 0;
    if (frame.len > 0 && data != nullptr) {
        std::memcpy(frame.data, data, frame.len);
    }
    (void)dc_rx_frame(&node_, &frame, rx_mono_us);
}

const dc_frame_t* GnssNode::peek_tx(uint64_t now_us)
{
    return dc_tx_peek(&node_, 0, now_us);
}

void GnssNode::pop_tx()
{
    dc_tx_pop(&node_, 0);
}

bool GnssNode::tx_empty()
{
    return dc_tx_peek(&node_, 0, 0) == nullptr;
}

bool GnssNode::is_timesync_frame(const dc_frame_t& frame)
{
    // DroneCAN message frame: bit 7 == 0 (message, not service), bits 23..8 == data_type_id.
    const bool is_service = ((frame.id >> 7) & 1U) != 0;
    const uint16_t dtid = static_cast<uint16_t>((frame.id >> 8) & 0xFFFFU);
    return !is_service && dtid == UAVCAN_PROTOCOL_GLOBALTIMESYNC_ID;
}

void GnssNode::on_timesync_tx_complete(uint64_t tx_mono_us)
{
    clock_.on_timesync_tx_complete(tx_mono_us);
}

void GnssNode::tick(const NodeStatusInput& status, uint64_t now_us)
{
    now_us_ = now_us;

    if (restart_ != RestartAction::none) {
        services_.info.status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_OFFLINE;
    } else if (!status.gnss_configured) {
        services_.info.status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_INITIALIZATION;
    } else {
        services_.info.status.mode = UAVCAN_PROTOCOL_NODESTATUS_MODE_OPERATIONAL;
    }

    if (!status.gnss_healthy) {
        services_.info.status.health = status.gnss_configured
                                           ? UAVCAN_PROTOCOL_NODESTATUS_HEALTH_ERROR
                                           : UAVCAN_PROTOCOL_NODESTATUS_HEALTH_WARNING;
    } else if (status.fix_status < drivers::GnssFixStatus::fix_2d || status.can_errors || status.prev_fault) {
        services_.info.status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_WARNING;
    } else {
        services_.info.status.health = UAVCAN_PROTOCOL_NODESTATUS_HEALTH_OK;
    }

    services_.info.status.vendor_specific_status_code =
        encode_vendor_status(status, clock_.is_synced(now_us));

    dc_node_tick(&node_, now_us);
    dc_services_tick(&services_, now_us);

    // Publish GlobalTimeSync if we are the active master and have a node ID.
    if (node_.node_id != 0 && config_ != nullptr) {
        const bool master_en = config_->get(ParamId::timesync_master) != 0;
        uint64_t prev_tx_ts = 0;
        if (clock_.poll_master_tx(node_.node_id, master_en, now_us, prev_tx_ts)) {
            struct uavcan_protocol_GlobalTimeSync msg{};
            msg.previous_transmission_timestamp_usec = prev_tx_ts;
            uint8_t buf[UAVCAN_PROTOCOL_GLOBALTIMESYNC_MAX_SIZE];
            const int32_t n = dc_encode_uavcan_protocol_GlobalTimeSync(&msg, buf, classic_tao);
            if (n >= 0) {
                (void)dc_publish(&node_, UAVCAN_PROTOCOL_GLOBALTIMESYNC_ID,
                                 UAVCAN_PROTOCOL_GLOBALTIMESYNC_CRC_SEED, prio_timesync,
                                 buf, static_cast<uint16_t>(n), now_us);
            }
        }
    }
}

void GnssNode::publish_solution(const drivers::GnssSolution& sol, uint64_t now_us)
{
    now_us_ = now_us;

    if (sol.utc_valid && sol.utc_us != 0) {
        clock_.on_gnss_utc(sol.utc_us, sol.rx_mono_us);
    }

    if (node_.node_id == 0 || config_ == nullptr) return;

    if (config_->get(ParamId::pub_fix2) != 0) {
        publish_fix2_(sol, now_us);
    }
    if (config_->get(ParamId::pub_fix_legacy) != 0) {
        publish_fix_legacy_(sol, now_us);
    }
}

void GnssNode::publish_fix2_(const drivers::GnssSolution& sol, uint64_t now_us)
{
    struct uavcan_equipment_gnss_Fix2 msg{};
    msg.timestamp.usec = clock_.monotonic_to_global(sol.rx_mono_us, now_us);

    if (sol.utc_valid && sol.utc_us != 0) {
        msg.gnss_timestamp.usec = sol.utc_us;
        msg.gnss_time_standard = UAVCAN_EQUIPMENT_GNSS_FIX2_GNSS_TIME_STANDARD_UTC;
    } else if (sol.gps_time_valid && sol.gps_us != 0) {
        msg.gnss_timestamp.usec = sol.gps_us;
        msg.gnss_time_standard = UAVCAN_EQUIPMENT_GNSS_FIX2_GNSS_TIME_STANDARD_GPS;
    } else {
        msg.gnss_timestamp.usec = 0;
        msg.gnss_time_standard = UAVCAN_EQUIPMENT_GNSS_FIX2_GNSS_TIME_STANDARD_NONE;
    }
    msg.num_leap_seconds = sol.num_leap_seconds;

    msg.longitude_deg_1e8 = sol.lon_deg_1e8;
    msg.latitude_deg_1e8 = sol.lat_deg_1e8;
    msg.height_ellipsoid_mm = sol.height_ellipsoid_mm;
    msg.height_msl_mm = sol.height_msl_mm;
    msg.ned_velocity[0] = sol.vel_ned_m_s[0];
    msg.ned_velocity[1] = sol.vel_ned_m_s[1];
    msg.ned_velocity[2] = sol.vel_ned_m_s[2];

    msg.sats_used = sol.sats_used > 63U ? 63U : sol.sats_used;
    msg.status = static_cast<uint8_t>(sol.status);
    msg.mode = static_cast<uint8_t>(sol.mode);
    msg.sub_mode = static_cast<uint8_t>(sol.sub_mode);
    msg.pdop = clamp_f16(sol.pdop);

    // 6-element diagonal covariance: [pos_N, pos_E, pos_D, vel_N, vel_E, vel_D]
    msg.covariance.len = 6;
    const float h_var = var_f16(sol.h_acc_m);
    const float v_var = var_f16(sol.v_acc_m);
    const float s_var = var_f16(sol.s_acc_m_s);
    msg.covariance.data[0] = h_var;
    msg.covariance.data[1] = h_var;
    msg.covariance.data[2] = v_var;
    msg.covariance.data[3] = s_var;
    msg.covariance.data[4] = s_var;
    msg.covariance.data[5] = s_var;

    if (sol.has_ecef && config_->get(ParamId::pub_ecef) != 0) {
        msg.ecef_position_velocity.len = 1;
        auto& ecef = msg.ecef_position_velocity.data[0];
        for (int i = 0; i < 3; i++) {
            ecef.position_xyz_mm[i] = sol.ecef_pos_mm[i];
            ecef.velocity_xyz[i] = sol.ecef_vel_m_s[i];
        }
        ecef.covariance.len = 6;
        const float ep_var = var_f16(sol.ecef_p_acc_m);
        const float es_var = var_f16(sol.ecef_s_acc_m_s);
        ecef.covariance.data[0] = ep_var;
        ecef.covariance.data[1] = ep_var;
        ecef.covariance.data[2] = ep_var;
        ecef.covariance.data[3] = es_var;
        ecef.covariance.data[4] = es_var;
        ecef.covariance.data[5] = es_var;
    } else {
        msg.ecef_position_velocity.len = 0;
    }

    uint8_t buf[UAVCAN_EQUIPMENT_GNSS_FIX2_MAX_SIZE];
    const int32_t n = dc_encode_uavcan_equipment_gnss_Fix2(&msg, buf, classic_tao);
    if (n >= 0) {
        (void)dc_publish(&node_, UAVCAN_EQUIPMENT_GNSS_FIX2_ID,
                         UAVCAN_EQUIPMENT_GNSS_FIX2_CRC_SEED, prio_gnss_fix,
                         buf, static_cast<uint16_t>(n), now_us);
    }
}

void GnssNode::publish_fix_legacy_(const drivers::GnssSolution& sol, uint64_t now_us)
{
    struct uavcan_equipment_gnss_Fix msg{};
    msg.timestamp.usec = clock_.monotonic_to_global(sol.rx_mono_us, now_us);

    if (sol.utc_valid && sol.utc_us != 0) {
        msg.gnss_timestamp.usec = sol.utc_us;
        msg.gnss_time_standard = UAVCAN_EQUIPMENT_GNSS_FIX_GNSS_TIME_STANDARD_UTC;
    } else if (sol.gps_time_valid && sol.gps_us != 0) {
        msg.gnss_timestamp.usec = sol.gps_us;
        msg.gnss_time_standard = UAVCAN_EQUIPMENT_GNSS_FIX_GNSS_TIME_STANDARD_GPS;
    } else {
        msg.gnss_timestamp.usec = 0;
        msg.gnss_time_standard = UAVCAN_EQUIPMENT_GNSS_FIX_GNSS_TIME_STANDARD_NONE;
    }
    msg.num_leap_seconds = sol.num_leap_seconds;

    msg.longitude_deg_1e8 = sol.lon_deg_1e8;
    msg.latitude_deg_1e8 = sol.lat_deg_1e8;
    msg.height_ellipsoid_mm = sol.height_ellipsoid_mm;
    msg.height_msl_mm = sol.height_msl_mm;
    msg.ned_velocity[0] = clamp_f16(sol.vel_ned_m_s[0]);
    msg.ned_velocity[1] = clamp_f16(sol.vel_ned_m_s[1]);
    msg.ned_velocity[2] = clamp_f16(sol.vel_ned_m_s[2]);
    msg.sats_used = sol.sats_used > 63U ? 63U : sol.sats_used;
    msg.status = static_cast<uint8_t>(sol.status);
    msg.pdop = clamp_f16(sol.pdop);

    msg.position_covariance.len = 9;
    const float h_var = var_f16(sol.h_acc_m);
    const float v_var = var_f16(sol.v_acc_m);
    msg.position_covariance.data[0] = h_var;
    msg.position_covariance.data[4] = h_var;
    msg.position_covariance.data[8] = v_var;

    msg.velocity_covariance.len = 9;
    const float s_var = var_f16(sol.s_acc_m_s);
    msg.velocity_covariance.data[0] = s_var;
    msg.velocity_covariance.data[4] = s_var;
    msg.velocity_covariance.data[8] = s_var;

    uint8_t buf[UAVCAN_EQUIPMENT_GNSS_FIX_MAX_SIZE];
    const int32_t n = dc_encode_uavcan_equipment_gnss_Fix(&msg, buf, classic_tao);
    if (n >= 0) {
        (void)dc_publish(&node_, UAVCAN_EQUIPMENT_GNSS_FIX_ID,
                         UAVCAN_EQUIPMENT_GNSS_FIX_CRC_SEED, prio_gnss_fix + 1U,
                         buf, static_cast<uint16_t>(n), now_us);
    }
}

void GnssNode::publish_auxiliary(const drivers::GnssAuxiliary& aux, uint64_t now_us)
{
    now_us_ = now_us;
    if (node_.node_id == 0 || config_ == nullptr || config_->get(ParamId::pub_aux) == 0) return;

    struct uavcan_equipment_gnss_Auxiliary msg{};
    msg.gdop = clamp_f16(aux.gdop);
    msg.pdop = clamp_f16(aux.pdop);
    msg.hdop = clamp_f16(aux.hdop);
    msg.vdop = clamp_f16(aux.vdop);
    msg.tdop = clamp_f16(aux.tdop);
    msg.ndop = clamp_f16(aux.ndop);
    msg.edop = clamp_f16(aux.edop);
    msg.sats_visible = aux.sats_visible > 127U ? 127U : aux.sats_visible;
    msg.sats_used = aux.sats_used > 63U ? 63U : aux.sats_used;

    uint8_t buf[UAVCAN_EQUIPMENT_GNSS_AUXILIARY_MAX_SIZE];
    const int32_t n = dc_encode_uavcan_equipment_gnss_Auxiliary(&msg, buf, classic_tao);
    if (n >= 0) {
        (void)dc_publish(&node_, UAVCAN_EQUIPMENT_GNSS_AUXILIARY_ID,
                         UAVCAN_EQUIPMENT_GNSS_AUXILIARY_CRC_SEED, prio_gnss_aux,
                         buf, static_cast<uint16_t>(n), now_us);
    }
}

void GnssNode::on_rtcm_(dc_node_t*, const dc_transfer_t* t, void* user)
{
    auto* self = static_cast<GnssNode*>(user);
    struct uavcan_equipment_gnss_RTCMStream msg{};
    if (dc_decode_uavcan_equipment_gnss_RTCMStream(t->payload, t->length, &msg, classic_tao) < 0) {
        return;
    }
    if (self->rtcm_cb_ != nullptr && msg.data.len > 0) {
        self->rtcm_cb_(msg.data.data, msg.data.len, msg.protocol_id, self->rtcm_user_);
    }
}

void GnssNode::on_timesync_(dc_node_t*, const dc_transfer_t* t, void* user)
{
    auto* self = static_cast<GnssNode*>(user);
    struct uavcan_protocol_GlobalTimeSync msg{};
    if (dc_decode_uavcan_protocol_GlobalTimeSync(t->payload, t->length, &msg, classic_tao) < 0) {
        return;
    }
    self->clock_.on_timesync_rx(t->source, t->transfer_id,
                                msg.previous_transmission_timestamp_usec,
                                self->last_rx_mono_us_);
}

void GnssNode::on_param_getset_(dc_node_t* node, const dc_transfer_t* t, void* user)
{
    auto* self = static_cast<GnssNode*>(user);
    struct uavcan_protocol_param_GetSetRequest req{};
    if (dc_decode_uavcan_protocol_param_GetSetRequest(t->payload, t->length, &req, classic_tao) < 0) {
        return;
    }

    struct uavcan_protocol_param_GetSetResponse resp{};
    resp.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY;
    resp.default_value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_EMPTY;
    resp.min_value.union_tag = UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_EMPTY;
    resp.max_value.union_tag = UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_EMPTY;

    const ParamDesc* desc = nullptr;
    if (req.name.len > 0) {
        desc = Config::find_by_name(reinterpret_cast<const char*>(req.name.data), req.name.len);
    } else {
        desc = Config::describe(req.index);
    }

    if (desc != nullptr && self->config_ != nullptr) {
        bool changed = false;
        if (req.value.union_tag == UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE) {
            changed = self->config_->set(desc->id, req.value.integer_value);
        } else if (req.value.union_tag == UAVCAN_PROTOCOL_PARAM_VALUE_BOOLEAN_VALUE) {
            changed = self->config_->set(desc->id, req.value.boolean_value ? 1 : 0);
        } else if (req.value.union_tag == UAVCAN_PROTOCOL_PARAM_VALUE_REAL_VALUE &&
                   std::isfinite(req.value.real_value)) {
            changed = self->config_->set(desc->id, static_cast<int64_t>(std::lroundf(req.value.real_value)));
        }

        if (changed && self->cfg_cb_ != nullptr) {
            self->cfg_cb_(*self->config_, self->cfg_user_);
        }

        resp.value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE;
        resp.value.integer_value = self->config_->get(desc->id);
        resp.default_value.union_tag = UAVCAN_PROTOCOL_PARAM_VALUE_INTEGER_VALUE;
        resp.default_value.integer_value = desc->def_val;
        resp.min_value.union_tag = UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_INTEGER_VALUE;
        resp.min_value.integer_value = desc->min_val;
        resp.max_value.union_tag = UAVCAN_PROTOCOL_PARAM_NUMERICVALUE_INTEGER_VALUE;
        resp.max_value.integer_value = desc->max_val;
        copy_bytes(resp.name.data, resp.name.len, sizeof(resp.name.data), desc->name);
    }

    uint8_t buf[UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_MAX_SIZE];
    const int32_t n = dc_encode_uavcan_protocol_param_GetSetResponse(&resp, buf, classic_tao);
    if (n >= 0) {
        (void)dc_respond(node, t, UAVCAN_PROTOCOL_PARAM_GETSET_RESPONSE_CRC_SEED,
                         buf, static_cast<uint16_t>(n), self->now_us_);
    }
}

void GnssNode::on_param_opcode_(dc_node_t* node, const dc_transfer_t* t, void* user)
{
    auto* self = static_cast<GnssNode*>(user);
    struct uavcan_protocol_param_ExecuteOpcodeRequest req{};
    if (dc_decode_uavcan_protocol_param_ExecuteOpcodeRequest(t->payload, t->length, &req, classic_tao) < 0) {
        return;
    }

    struct uavcan_protocol_param_ExecuteOpcodeResponse resp{};
    resp.ok = false;

    if (self->config_ != nullptr && self->flash_ != nullptr) {
        if (req.opcode == UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_SAVE) {
            resp.ok = config_save(*self->flash_, *self->config_);
        } else if (req.opcode == UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_REQUEST_OPCODE_ERASE) {
            resp.ok = config_erase(*self->flash_, *self->config_);
            if (resp.ok && self->cfg_cb_ != nullptr) {
                self->cfg_cb_(*self->config_, self->cfg_user_);
            }
        }
    }

    uint8_t buf[UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_MAX_SIZE];
    const int32_t n = dc_encode_uavcan_protocol_param_ExecuteOpcodeResponse(&resp, buf, classic_tao);
    if (n >= 0) {
        (void)dc_respond(node, t, UAVCAN_PROTOCOL_PARAM_EXECUTEOPCODE_RESPONSE_CRC_SEED,
                         buf, static_cast<uint16_t>(n), self->now_us_);
    }
}

void GnssNode::on_restart_(dc_node_t* node, const dc_transfer_t* t, void* user)
{
    auto* self = static_cast<GnssNode*>(user);
    struct uavcan_protocol_RestartNodeRequest req{};
    if (dc_decode_uavcan_protocol_RestartNodeRequest(t->payload, t->length, &req, classic_tao) < 0) {
        return;
    }

    struct uavcan_protocol_RestartNodeResponse resp{};
    resp.ok = (req.magic_number == UAVCAN_PROTOCOL_RESTARTNODE_REQUEST_MAGIC_NUMBER);
    if (resp.ok && self->restart_ == RestartAction::none) {
        self->restart_ = RestartAction::reboot;
    }

    uint8_t buf[UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_MAX_SIZE];
    const int32_t n = dc_encode_uavcan_protocol_RestartNodeResponse(&resp, buf, classic_tao);
    if (n >= 0) {
        (void)dc_respond(node, t, UAVCAN_PROTOCOL_RESTARTNODE_RESPONSE_CRC_SEED,
                         buf, static_cast<uint16_t>(n), self->now_us_);
    }
}

void GnssNode::on_begin_update_(dc_node_t* node, const dc_transfer_t* t, void* user)
{
    auto* self = static_cast<GnssNode*>(user);
    struct uavcan_protocol_file_BeginFirmwareUpdateRequest req{};
    if (dc_decode_uavcan_protocol_file_BeginFirmwareUpdateRequest(t->payload, t->length, &req, classic_tao) < 0) {
        return;
    }

    struct uavcan_protocol_file_BeginFirmwareUpdateResponse resp{};
    if (self->restart_ == RestartAction::firmware_update) {
        resp.error = UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_IN_PROGRESS;
    } else {
        resp.error = UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_ERROR_OK;
        self->update_req_.server_node_id = (req.source_node_id != 0) ? req.source_node_id : t->source;
        size_t len = req.image_file_remote_path.path.len;
        if (len >= sizeof(self->update_req_.path)) len = sizeof(self->update_req_.path) - 1U;
        std::memcpy(self->update_req_.path, req.image_file_remote_path.path.data, len);
        self->update_req_.path[len] = '\0';
        self->restart_ = RestartAction::firmware_update;
    }

    uint8_t buf[UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_MAX_SIZE];
    const int32_t n = dc_encode_uavcan_protocol_file_BeginFirmwareUpdateResponse(&resp, buf, classic_tao);
    if (n >= 0) {
        (void)dc_respond(node, t, UAVCAN_PROTOCOL_FILE_BEGINFIRMWAREUPDATE_RESPONSE_CRC_SEED,
                         buf, static_cast<uint16_t>(n), self->now_us_);
    }
}

}  // namespace globalnav
