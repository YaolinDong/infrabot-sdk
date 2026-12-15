/* SPDX-License-Identifier: Apache-2.0 */
#include "infrabot/robot.hpp"
#include "infrabot_ik/math.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace infrabot {
namespace {
infrabot_ik::Pose transform(const ToolParams& p) {
    return infrabot_ik::origin_pose({p.tcp_m[0], p.tcp_m[1], p.tcp_m[2]},
                                    {p.rpy_rad[0], p.rpy_rad[1], p.rpy_rad[2]});
}

infrabot_ik::Pose unpack(const Pose& p) {
    infrabot_ik::Pose out;
    out.position = {p[0], p[1], p[2]};
    for (int i = 0; i < 9; ++i) out.rotation.m[i / 3][i % 3] = p[3 + i];
    return out;
}

Pose pack(const infrabot_ik::Pose& p) {
    Pose out{float(p.position.x), float(p.position.y), float(p.position.z)};
    for (int i = 0; i < 9; ++i) out[3 + i] = float(p.rotation.m[i / 3][i % 3]);
    return out;
}

ToolParams decode(const InfrabotToolRecord& r, uint8_t id, const InfrabotToolReply& reply) {
    ToolParams p;
    p.name.assign(r.name, strnlen(r.name, sizeof(r.name)));
    p.id = id;
    p.revision = r.revision;
    p.mass_kg = r.mass_kg;
    std::memcpy(p.com_m.data(), r.com_m, sizeof(r.com_m));
    std::memcpy(p.tcp_m.data(), r.tcp_m, sizeof(r.tcp_m));
    std::memcpy(p.rpy_rad.data(), r.rpy_rad, sizeof(r.rpy_rad));
    p.active = id == reply.active_id && std::memcmp(&r, &reply.applied, sizeof(r)) == 0;
    p.flash_pending = reply.flags & INFRABOT_TOOL_PENDING;
    p.flash_failed = reply.flags & INFRABOT_TOOL_FLASH_FAILED;
    return p;
}

bool valid_name(const std::string& name) {
    return !name.empty() && name.size() < INFRABOT_TOOL_NAME_BYTES && name.front() != ' ' &&
           name.back() != ' ' &&
           name.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_ -") ==
               std::string::npos;
}

bool valid_geometry(const ToolParams& p) {
    if (!(p.mass_kg >= 0 && p.mass_kg <= 10)) return false;
    for (int i = 0; i < 3; ++i)
        if (!(std::abs(p.com_m[i]) <= 1 && std::abs(p.tcp_m[i]) <= 1 && std::abs(p.rpy_rad[i]) <= 3.14160f))
            return false;
    return true;
}

bool valid(const ToolParams& p) {
    if (!valid_name(p.name)) return false;
    if (p.id == INFRABOT_TOOL_FLANGE)
        return p.name == "Flange" && !p.revision && p.mass_kg == 0 && p.com_m == std::array<float, 3>{} &&
               p.tcp_m == p.com_m && p.rpy_rad == p.com_m;
    return p.id < INFRABOT_TOOL_SLOTS && p.name != "Flange" && p.revision && valid_geometry(p);
}

bool valid_snapshot_flags(uint8_t flags) {
    return flags == 0 || flags == INFRABOT_TOOL_PENDING ||
           flags == (INFRABOT_TOOL_PENDING | INFRABOT_TOOL_FLASH_FAILED);
}
bool valid_snapshot(const InfrabotToolReply& r) {
    if (r.active_id > INFRABOT_TOOL_FLANGE || !valid_snapshot_flags(r.flags)) return false;
    const auto active = decode(r.applied, r.active_id, r);
    if (!valid(active) || infrabot_tool_frame_key(active.tcp_m.data(), active.rpy_rad.data()) != r.frame_key)
        return false;
    const InfrabotToolRecord empty{};
    for (uint8_t i = 0; i < INFRABOT_TOOL_SLOTS; ++i) {
        const auto& record = r.saved[i];
        if (!record.name[0]) {
            if (std::memcmp(&record, &empty, sizeof(record))) return false;
            continue;
        }
        if (!valid(decode(record, i, r))) return false;
        for (uint8_t j = 0; j < i; ++j)
            if (std::strcmp(record.name, r.saved[j].name) == 0) return false;
    }
    return true;
}
} // namespace

Pose ToolParams::tcp_location() const {
    return pack(transform(*this));
}
Pose ToolParams::to_tcp(const Pose& flange) const {
    return pack(infrabot_ik::compose(unpack(flange), transform(*this)));
}
Pose ToolParams::to_flange(const Pose& tcp) const {
    const auto offset = transform(*this);
    const auto inverse = offset.rotation.transpose();
    return pack(infrabot_ik::compose(unpack(tcp), {inverse * -offset.position, inverse}));
}
Pose Robot::forward_tcp(const std::array<float, 7>& joints, const ToolParams& tool) {
    return tool.to_tcp(forward(joints));
}

bool Tool::read_active(const std::string& address, ToolParams& out, std::string& error, uint16_t command_port,
                       uint16_t telemetry_port) {
    Robot probe(address, command_port, telemetry_port);
    return probe.connect_impl(error, true) && Tool(probe).params(out, error);
}

bool Tool::snapshot(InfrabotToolReply& reply, std::string& error) const {
    if (!robot_.read_tools(reply, error)) return false;
    if (valid_snapshot(reply)) return true;
    error = "工具快照无效，请检查工具档案及固件版本";
    return false;
}
bool Tool::params(ToolParams& out, std::string& error) const {
    InfrabotToolReply r;
    if (!snapshot(r, error)) return false;
    out = decode(r.applied, r.active_id, r);
    return true;
}
bool Tool::name(std::string& out, std::string& error) const {
    ToolParams p;
    if (!params(p, error)) return false;
    out = p.name;
    return true;
}
bool Tool::params(const std::string& name, ToolParams& out, std::string& error) const {
    InfrabotToolReply r;
    if (!snapshot(r, error)) return false;
    if (name == "Flange") {
        const InfrabotToolRecord flange{"Flange", 0, 0, {}, {}, {}};
        out = decode(flange, INFRABOT_TOOL_FLANGE, r);
        return true;
    }
    for (uint8_t i = 0; i < INFRABOT_TOOL_SLOTS; ++i) {
        if (r.saved[i].name[0] && name == r.saved[i].name) {
            out = decode(r.saved[i], i, r);
            return true;
        }
    }
    error = "工具库中没有该名称：" + name;
    return false;
}
bool Tool::list(std::vector<std::string>& names, std::string& error) const {
    InfrabotToolReply r;
    if (!snapshot(r, error)) return false;
    names = {"Flange"};
    for (const auto& record : r.saved)
        if (record.name[0]) names.emplace_back(record.name);
    return true;
}
bool Tool::exist(const std::string& name, bool& found, std::string& error) const {
    std::vector<std::string> names;
    if (!list(names, error)) return false;
    found = std::find(names.begin(), names.end(), name) != names.end();
    return true;
}

namespace {
bool accepted(const InfrabotToolResult& result, std::string& error) {
    switch (result.status) {
    case INFRABOT_TOOL_OK: return true;
    case INFRABOT_TOOL_BUSY: error = "工具操作忙，请关闭屏幕工具页并检查控制权"; break;
    case INFRABOT_TOOL_INVALID: error = "工具名称或参数无效"; break;
    case INFRABOT_TOOL_CHANGED: error = "工具库已变化，请重新读取后再操作"; break;
    case INFRABOT_TOOL_EXPIRED: error = "工具请求已过期，请检查连接并重新读取工具库"; break;
    case INFRABOT_TOOL_FULL: error = "工具库已满"; break;
    case INFRABOT_TOOL_UNSAVED: error = "等待写入 Flash 的工具操作已满"; break;
    case INFRABOT_TOOL_STOPPED: error = "工具操作已停止"; break;
    case INFRABOT_TOOL_DRAFT: error = "屏幕上有未完成的工具草稿或标定结果"; break;
    case INFRABOT_TOOL_NOT_READY: error = "控制板未就绪，请检查 IDLE、静止状态和驱动状态"; break;
    case INFRABOT_TOOL_FAILED: error = "工具管理操作失败，请重新读取工具库"; break;
    default: error = "无法识别工具操作应答";
    }
    return false;
}

} // namespace

bool Tool::edit(uint8_t op, const std::string& name, const std::string& new_name, const ToolParams* params,
                ToolParams& out, std::string& error) const {
    const bool create = op == INFRABOT_TOOL_ADD, change = op == INFRABOT_TOOL_UPDATE;
    if (!valid_name(name) || (name == "Flange" && op != INFRABOT_TOOL_SWITCH) ||
        ((create || change) && (!valid_name(new_name) || new_name == "Flange"))) {
        error = "工具名为 1–13 个英文字母、数字、空格、下划线或连字符，首尾无空格，Flange 保留";
        return false;
    }
    if (params && !valid_geometry(*params)) {
        error = "工具参数含非有限值或越界";
        return false;
    }
    InfrabotToolReply before;
    if (!snapshot(before, error)) return false;
    InfrabotToolCommand q{};
    q.library_key = infrabot_tool_library_key(&before);
    q.op = op;
    q.id = INFRABOT_TOOL_FLANGE;
    for (uint8_t i = 0; i < INFRABOT_TOOL_SLOTS; ++i) {
        if (!before.saved[i].name[0]) continue;
        if (name == before.saved[i].name) q.id = i;
        if ((create || (change && new_name != name)) && new_name == before.saved[i].name) {
            error = "已存在同名工具";
            return false;
        }
    }
    if (!create && name != "Flange" && q.id == INFRABOT_TOOL_FLANGE) {
        error = "工具库中没有该名称：" + name;
        return false;
    }
    if (op == INFRABOT_TOOL_REMOVE && q.id == before.active_id) {
        error = "不能删除当前工具，请先切换到其他工具或 Flange";
        return false;
    }
    if (create || change) {
        if (change) {
            q.record = before.saved[q.id];
            if (params && params->revision &&
                (params->id != q.id || params->name != name || q.record.revision != params->revision)) {
                error = "工具来源或修订号不匹配，请先重新读取已保存的工具";
                return false;
            }
        }
        std::memset(q.record.name, 0, sizeof(q.record.name));
        std::memcpy(q.record.name, new_name.data(), new_name.size());
        if (params) {
            q.record.mass_kg = params->mass_kg;
            std::memcpy(q.record.com_m, params->com_m.data(), sizeof(q.record.com_m));
            std::memcpy(q.record.tcp_m, params->tcp_m.data(), sizeof(q.record.tcp_m));
            std::memcpy(q.record.rpy_rad, params->rpy_rad.data(), sizeof(q.record.rpy_rad));
        }
    }
    InfrabotToolResult result;
    if (!robot_.tool_command(q, result, error) || !accepted(result, error)) return false;
    auto expected = q.record;
    if (create) {
        if (result.id >= INFRABOT_TOOL_SLOTS || before.saved[result.id].name[0]) {
            error = "新工具槽位无效，请重新读取工具库";
            return false;
        }
        expected.revision = 1;
    } else if (change) {
        if (std::memcmp(&expected, &before.saved[q.id], sizeof(expected)) && !++expected.revision)
            expected.revision = 1;
    } else if (op == INFRABOT_TOOL_SWITCH) {
        before.active_id = q.id;
        before.applied =
            q.id == INFRABOT_TOOL_FLANGE ? InfrabotToolRecord{"Flange", 0, 0, {}, {}, {}} : before.saved[q.id];
        expected = before.applied;
    } else {
        q.id = before.active_id;
        expected = before.applied;
    }
    before.flags = result.flags;
    ToolParams p = decode(result.record, result.id, before);
    if ((!create && result.id != q.id) || std::memcmp(&expected, &result.record, sizeof(expected)) ||
        !valid(p) || !valid_snapshot_flags(result.flags)) {
        error = "工具回读与预期不符，请重新读取工具库";
        return false;
    }
    out = std::move(p);
    return true;
}

bool Tool::add(const std::string& name, const ToolParams& p, ToolParams& out, std::string& error) const {
    return edit(INFRABOT_TOOL_ADD, name, name, &p, out, error);
}
bool Tool::update(const std::string& name, const ToolParams& p, ToolParams& out, std::string& error) const {
    return edit(INFRABOT_TOOL_UPDATE, name, name, &p, out, error);
}
bool Tool::rename(const std::string& name, const std::string& next, ToolParams& out, std::string& error) const {
    return edit(INFRABOT_TOOL_UPDATE, name, next, nullptr, out, error);
}
bool Tool::remove(const std::string& name, ToolParams& out, std::string& error) const {
    return edit(INFRABOT_TOOL_REMOVE, name, "", nullptr, out, error);
}
bool Tool::switch_tool(const std::string& name, ToolParams& out, std::string& error) const {
    return edit(INFRABOT_TOOL_SWITCH, name, "", nullptr, out, error);
}

} // namespace infrabot
