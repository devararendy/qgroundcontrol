#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <span>
#include <vector>

/// Finds USB HID force feedback (Physical Interface Device, usage page 0x0F) fields in a report descriptor,
/// so reports are laid out the way each wheel declares them instead of the way one brand does.
class PidDescriptor
{
public:
    enum class ReportType
    {
        Output,
        Feature,
    };

    struct Field
    {
        ReportType type = ReportType::Output;
        uint8_t reportId = 0;
        size_t bitOffset = 0;
        size_t bitSize = 0;
        size_t count = 0;
        int32_t logicalMin = 0;
        int32_t logicalMax = 0;
        bool isArray = false;
        std::vector<uint16_t> usages;
        std::vector<uint16_t> collections;
    };

    using Report = std::vector<uint8_t>;

    explicit PidDescriptor(std::span<const uint8_t> descriptor);

    /// First field with this usage inside the given collection.
    [[nodiscard]] const Field* find(ReportType type, uint16_t collection, uint16_t usage) const;

    /// First field directly inside the given collection, for fields whose own usage is not a force feedback one.
    [[nodiscard]] const Field* findFirst(ReportType type, uint16_t collection) const;

    /// Empty report holding the field, including the leading report ID byte.
    [[nodiscard]] Report makeReport(const Field& field) const;

    /// Sets a numeric field, clamped to its logical range.
    static void setValue(Report& report, const Field& field, uint16_t usage, int32_t value);

    /// Sets the first value of a field, clamped to its logical range.
    static void setFirst(Report& report, const Field& field, int32_t value);

    /// Sets a numeric field to all ones, which PID defines as "no value" (infinite duration, no trigger button).
    static void setNull(Report& report, const Field& field, uint16_t usage);

    /// Picks one of the choices a field offers, whether it is declared as an array or as one bit per choice.
    static void select(Report& report, const Field& field, uint16_t usage);

    [[nodiscard]] static std::optional<uint32_t> value(std::span<const uint8_t> report, const Field& field, uint16_t usage);

private:
    static std::optional<size_t> _bitOffset(const Field& field, uint16_t usage);
    static void _write(Report& report, size_t bitOffset, size_t bitSize, uint32_t value);

    std::vector<Field> _fields;
};
