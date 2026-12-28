#include "PidDescriptor.h"

#include <algorithm>
#include <map>
#include <utility>

namespace {

constexpr uint16_t PID_USAGE_PAGE = 0x0F;

constexpr uint8_t ITEM_USAGE_PAGE = 0x04;
constexpr uint8_t ITEM_USAGE = 0x08;
constexpr uint8_t ITEM_LOGICAL_MIN = 0x14;
constexpr uint8_t ITEM_USAGE_MIN = 0x18;
constexpr uint8_t ITEM_LOGICAL_MAX = 0x24;
constexpr uint8_t ITEM_USAGE_MAX = 0x28;
constexpr uint8_t ITEM_REPORT_SIZE = 0x74;
constexpr uint8_t ITEM_REPORT_ID = 0x84;
constexpr uint8_t ITEM_OUTPUT = 0x90;
constexpr uint8_t ITEM_REPORT_COUNT = 0x94;
constexpr uint8_t ITEM_COLLECTION = 0xA0;
constexpr uint8_t ITEM_PUSH = 0xA4;
constexpr uint8_t ITEM_FEATURE = 0xB0;
constexpr uint8_t ITEM_TAG_MASK = 0xFC;
constexpr uint8_t ITEM_POP = 0xB4;
constexpr uint8_t ITEM_END_COLLECTION = 0xC0;
constexpr uint8_t ITEM_LONG = 0xFE;
constexpr uint32_t MAIN_ITEM_VARIABLE = 0x02;

struct Globals
{
    uint16_t usagePage = 0;
    int32_t logicalMin = 0;
    int32_t logicalMax = 0;
    uint32_t reportSize = 0;
    uint32_t reportCount = 0;
    uint8_t reportId = 0;
};

}  // namespace

PidDescriptor::PidDescriptor(std::span<const uint8_t> descriptor)
{
    Globals globals;
    std::vector<Globals> globalsStack;
    std::vector<uint16_t> usages;
    std::vector<uint16_t> collections;
    uint16_t usageMin = 0;
    std::map<std::pair<ReportType, uint8_t>, size_t> reportBits;

    // Usages from other pages are kept as 0 so that positions inside a field stay right
    const auto pidUsage = [&globals](uint32_t data, size_t size) -> uint16_t {
        const uint16_t page = (size == 4) ? static_cast<uint16_t>(data >> 16) : globals.usagePage;
        return (page == PID_USAGE_PAGE) ? static_cast<uint16_t>(data) : 0;
    };

    size_t pos = 0;
    while (pos < descriptor.size()) {
        const uint8_t prefix = descriptor[pos++];
        if (prefix == ITEM_LONG) {
            pos += (pos < descriptor.size()) ? (descriptor[pos] + 2U) : 0U;
            continue;
        }

        const size_t size = ((prefix & 0x03) == 3) ? 4 : (prefix & 0x03);
        if ((pos + size) > descriptor.size()) {
            break;
        }
        uint32_t data = 0;
        for (size_t i = 0; i < size; i++) {
            data |= static_cast<uint32_t>(descriptor[pos + i]) << (8 * i);
        }
        pos += size;
        int32_t signedData = static_cast<int32_t>(data);
        if (size == 1) {
            signedData = static_cast<int8_t>(data);
        } else if (size == 2) {
            signedData = static_cast<int16_t>(data);
        }

        const uint8_t item = prefix & ITEM_TAG_MASK;
        switch (item) {
        case ITEM_USAGE_PAGE:
            globals.usagePage = static_cast<uint16_t>(data);
            break;
        case ITEM_LOGICAL_MIN:
            globals.logicalMin = signedData;
            break;
        case ITEM_LOGICAL_MAX:
            // Devices often write unsigned maximums such as 255 in a single byte
            globals.logicalMax = ((signedData < 0) && (globals.logicalMin >= 0)) ? static_cast<int32_t>(data) : signedData;
            break;
        case ITEM_REPORT_SIZE:
            globals.reportSize = data;
            break;
        case ITEM_REPORT_COUNT:
            globals.reportCount = data;
            break;
        case ITEM_REPORT_ID:
            globals.reportId = static_cast<uint8_t>(data);
            break;
        case ITEM_PUSH:
            globalsStack.push_back(globals);
            break;
        case ITEM_POP:
            if (!globalsStack.empty()) {
                globals = globalsStack.back();
                globalsStack.pop_back();
            }
            break;
        case ITEM_USAGE:
            usages.push_back(pidUsage(data, size));
            break;
        case ITEM_USAGE_MIN:
            usageMin = pidUsage(data, size);
            break;
        case ITEM_USAGE_MAX: {
            const uint16_t usageMax = pidUsage(data, size);
            for (uint32_t usage = usageMin; usage && (usage <= usageMax); usage++) {
                usages.push_back(static_cast<uint16_t>(usage));
            }
            break;
        }
        case ITEM_COLLECTION:
            collections.push_back(usages.empty() ? 0 : usages.back());
            usages.clear();
            break;
        case ITEM_END_COLLECTION:
            if (!collections.empty()) {
                collections.pop_back();
            }
            usages.clear();
            break;
        case ITEM_OUTPUT:
        case ITEM_FEATURE: {
            const ReportType type = (item == ITEM_OUTPUT) ? ReportType::Output : ReportType::Feature;
            size_t& bits = reportBits[{type, globals.reportId}];
            _fields.push_back({
                .type = type,
                .reportId = globals.reportId,
                .bitOffset = bits,
                .bitSize = globals.reportSize,
                .count = globals.reportCount,
                .logicalMin = globals.logicalMin,
                .logicalMax = globals.logicalMax,
                .isArray = !(data & MAIN_ITEM_VARIABLE),
                .usages = usages,
                .collections = collections,
            });
            bits += static_cast<size_t>(globals.reportSize) * globals.reportCount;
            usages.clear();
            break;
        }
        default:
            if ((item & 0x0C) == 0) {
                // Input: a main item, so it ends the list of local usages
                usages.clear();
            }
            break;
        }
    }
}

const PidDescriptor::Field* PidDescriptor::find(ReportType type, uint16_t collection, uint16_t usage) const
{
    const auto it = std::ranges::find_if(_fields, [=](const Field& field) {
        return (field.type == type) && (field.bitSize > 0) && (field.bitSize <= 32) && (std::ranges::find(field.collections, collection) != field.collections.end()) &&
            (std::ranges::find(field.usages, usage) != field.usages.end());
    });
    return (it == _fields.end()) ? nullptr : &*it;
}

const PidDescriptor::Field* PidDescriptor::findFirst(ReportType type, uint16_t collection) const
{
    const auto it =
        std::ranges::find_if(_fields, [=](const Field& field) { return (field.type == type) && !field.collections.empty() && (field.collections.back() == collection); });
    return (it == _fields.end()) ? nullptr : &*it;
}

PidDescriptor::Report PidDescriptor::makeReport(const Field& field) const
{
    size_t bits = 0;
    for (const Field& other : _fields) {
        if ((other.type == field.type) && (other.reportId == field.reportId)) {
            bits = std::max(bits, other.bitOffset + (other.bitSize * other.count));
        }
    }
    Report report(1 + ((bits + 7) / 8), 0);
    report[0] = field.reportId;
    return report;
}

void PidDescriptor::setValue(Report& report, const Field& field, uint16_t usage, int32_t value)
{
    if (const std::optional<size_t> offset = _bitOffset(field, usage)) {
        _write(report, *offset, field.bitSize, static_cast<uint32_t>(std::clamp(value, field.logicalMin, std::max(field.logicalMin, field.logicalMax))));
    }
}

void PidDescriptor::setFirst(Report& report, const Field& field, int32_t value)
{
    _write(report, field.bitOffset, field.bitSize, static_cast<uint32_t>(std::clamp(value, field.logicalMin, std::max(field.logicalMin, field.logicalMax))));
}

void PidDescriptor::setNull(Report& report, const Field& field, uint16_t usage)
{
    if (const std::optional<size_t> offset = _bitOffset(field, usage)) {
        _write(report, *offset, field.bitSize, UINT32_MAX);
    }
}

void PidDescriptor::select(Report& report, const Field& field, uint16_t usage)
{
    if (!field.isArray) {
        if (const std::optional<size_t> offset = _bitOffset(field, usage)) {
            _write(report, *offset, field.bitSize, 1);
        }
        return;
    }
    const auto it = std::ranges::find(field.usages, usage);
    if (it != field.usages.end()) {
        _write(report, field.bitOffset, field.bitSize, static_cast<uint32_t>(field.logicalMin + std::distance(field.usages.begin(), it)));
    }
}

std::optional<uint32_t> PidDescriptor::value(std::span<const uint8_t> report, const Field& field, uint16_t usage)
{
    const std::optional<size_t> offset = field.isArray ? std::optional<size_t>(field.bitOffset) : _bitOffset(field, usage);
    if (!offset || ((8 + *offset + field.bitSize) > (report.size() * 8))) {
        return std::nullopt;
    }
    uint32_t result = 0;
    for (size_t i = 0; i < field.bitSize; i++) {
        const size_t bit = 8 + *offset + i;
        result |= static_cast<uint32_t>((report[bit / 8] >> (bit % 8)) & 1U) << i;
    }
    return result;
}

std::optional<size_t> PidDescriptor::_bitOffset(const Field& field, uint16_t usage)
{
    const auto it = std::ranges::find(field.usages, usage);
    const size_t index = static_cast<size_t>(std::distance(field.usages.begin(), it));
    if ((it == field.usages.end()) || (index >= field.count)) {
        return std::nullopt;
    }
    return field.bitOffset + (index * field.bitSize);
}

void PidDescriptor::_write(Report& report, size_t bitOffset, size_t bitSize, uint32_t value)
{
    for (size_t i = 0; i < bitSize; i++) {
        const size_t bit = 8 + bitOffset + i;  // skip the report ID byte
        const uint8_t mask = static_cast<uint8_t>(1U << (bit % 8));
        report[bit / 8] = static_cast<uint8_t>((report[bit / 8] & ~mask) | (((value >> i) & 1U) ? mask : 0));
    }
}
