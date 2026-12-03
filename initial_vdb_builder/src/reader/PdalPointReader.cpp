// PDAL 点云读取器实现：
// 根据输入格式选择 PDAL reader stage，统一提取点的 X/Y/Z 和可选 RGB。
// streamPoints 使用 PDAL 流式管线和固定容量 PointTable，适合处理无法整体载入内存的超大点云；
// open/readNext 保留批量读取接口，供兼容旧调用方式或小数据调试使用。

#include "initial_vdb_builder/reader/PdalPointReader.h"

#include <algorithm>
#include <cmath>
#include <cstring>

namespace initial_vdb_builder {

namespace {

#ifdef INITIAL_VDB_BUILDER_WITH_PDAL
struct RgbLayout {
    bool available{false};
    pdal::Dimension::Type red_type{pdal::Dimension::Type::None};
    pdal::Dimension::Type green_type{pdal::Dimension::Type::None};
    pdal::Dimension::Type blue_type{pdal::Dimension::Type::None};
    pdal::Dimension::Id packed_id{pdal::Dimension::Id::Unknown};
    bool packed{false};
};

RgbLayout inspectRgbLayout(const pdal::PointLayout& layout) {
    RgbLayout result;
    result.available = layout.hasDim(pdal::Dimension::Id::Red) &&
        layout.hasDim(pdal::Dimension::Id::Green) &&
        layout.hasDim(pdal::Dimension::Id::Blue);
    if (result.available) {
        result.red_type = layout.dimType(pdal::Dimension::Id::Red);
        result.green_type = layout.dimType(pdal::Dimension::Id::Green);
        result.blue_type = layout.dimType(pdal::Dimension::Id::Blue);
    } else {
        result.packed_id = layout.findDim("rgb");
        result.packed = result.packed_id != pdal::Dimension::Id::Unknown;
        result.available = result.packed;
    }
    return result;
}

std::uint8_t toRgb8(double value, pdal::Dimension::Type type) {
    if (!std::isfinite(value)) return 255;
    if (type == pdal::Dimension::Type::Unsigned16 ||
        type == pdal::Dimension::Type::Signed16) {
        value /= 257.0;
    } else if ((type == pdal::Dimension::Type::Float ||
                type == pdal::Dimension::Type::Double) &&
               value >= 0.0 && value <= 1.0) {
        value *= 255.0;
    }
    return static_cast<std::uint8_t>(
        std::lround(std::clamp(value, 0.0, 255.0)));
}

template <typename PointAccessor, typename PackedAccessor>
void readRgb(
    const RgbLayout& layout,
    PointAccessor&& value,
    PackedAccessor&& packed_value,
    RawPoint& point) {
    point.has_rgb = layout.available;
    if (!point.has_rgb) {
        point.rgb = {};
        return;
    }
    if (layout.packed) {
        const float packed_float = packed_value(layout.packed_id);
        std::uint32_t packed = 0;
        std::memcpy(&packed, &packed_float, sizeof(packed));
        point.rgb.r = static_cast<std::uint8_t>((packed >> 16U) & 0xFFU);
        point.rgb.g = static_cast<std::uint8_t>((packed >> 8U) & 0xFFU);
        point.rgb.b = static_cast<std::uint8_t>(packed & 0xFFU);
        return;
    }
    point.rgb.r = toRgb8(value(pdal::Dimension::Id::Red), layout.red_type);
    point.rgb.g = toRgb8(value(pdal::Dimension::Id::Green), layout.green_type);
    point.rgb.b = toRgb8(value(pdal::Dimension::Id::Blue), layout.blue_type);
}
#endif

} // namespace

PdalPointReader::PdalPointReader(std::string format) : format_(std::move(format)) {}

std::string PdalPointReader::stageName() const {
    if (format_ == "las" || format_ == "laz") return "readers.las";
    if (format_ == "ply") return "readers.ply";
    if (format_ == "pcd") return "readers.pcd";
    return {};
}

bool PdalPointReader::open(const std::string& path) {
#ifdef INITIAL_VDB_BUILDER_WITH_PDAL
    try {
        const std::string stage_name = stageName();
        if (stage_name.empty()) {
            last_error_ = "unsupported PDAL reader format: " + format_;
            return false;
        }
        reader_ = factory_.createStage(stage_name);
        if (!reader_) {
            last_error_ = "PDAL stage is unavailable: " + stage_name;
            return false;
        }
        pdal::Options options;
        options.add("filename", path);
        reader_->setOptions(options);
        // execute 会生成完整 PointView，因此该接口会持有整份点云，不用于大数据构建主流程。
        reader_->prepare(table_);
        pdal::PointViewSet views = reader_->execute(table_);
        if (views.empty()) {
            last_error_ = "PDAL returned no point views";
            return false;
        }
        view_ = *views.begin();
        next_id_ = 0;
        return true;
    } catch (const std::exception& e) {
        last_error_ = std::string("PDAL open failed: ") + e.what();
        return false;
    }
#else
    (void)path;
    last_error_ = "PDAL support was not built; install PDAL and reconfigure CMake to read las/laz/ply/pcd";
    return false;
#endif
}

bool PdalPointReader::readNext(RawPoint& point) {
#ifdef INITIAL_VDB_BUILDER_WITH_PDAL
    if (!view_ || next_id_ >= view_->size()) return false;
    point.x = view_->getFieldAs<double>(pdal::Dimension::Id::X, next_id_);
    point.y = view_->getFieldAs<double>(pdal::Dimension::Id::Y, next_id_);
    point.z = view_->getFieldAs<double>(pdal::Dimension::Id::Z, next_id_);
    readRgb(
        inspectRgbLayout(*view_->layout()),
        [&](pdal::Dimension::Id id) { return view_->getFieldAs<double>(id, next_id_); },
        [&](pdal::Dimension::Id id) { return view_->getFieldAs<float>(id, next_id_); },
        point);
    ++next_id_;
    return true;
#else
    (void)point;
    return false;
#endif
}

bool PdalPointReader::streamPoints(const std::string& path, const std::function<bool(const RawPoint&)>& on_point) {
#ifdef INITIAL_VDB_BUILDER_WITH_PDAL
    try {
        const std::string stage_name = stageName();
        if (stage_name.empty()) {
            last_error_ = "unsupported PDAL reader format: " + format_;
            return false;
        }

        pdal::StageFactory factory;
        pdal::Stage* reader = factory.createStage(stage_name);
        if (!reader) {
            last_error_ = "PDAL stage is unavailable: " + stage_name;
            return false;
        }

        pdal::Options options;
        options.add("filename", path);
        reader->setOptions(options);

        // 固定容量表限制 PDAL 管线的工作缓冲区大小。
        pdal::FixedPointTable table(10000);
        RgbLayout rgb_layout;

        // 每读到一个点便调用上层回调，不创建包含全部点的 PointView。
        pdal::StreamCallbackFilter callback_filter;
        callback_filter.setInput(*reader);
        callback_filter.setCallback([&on_point, &rgb_layout](pdal::PointRef& ref) {
            RawPoint point;
            point.x = ref.getFieldAs<double>(pdal::Dimension::Id::X);
            point.y = ref.getFieldAs<double>(pdal::Dimension::Id::Y);
            point.z = ref.getFieldAs<double>(pdal::Dimension::Id::Z);
            readRgb(
                rgb_layout,
                [&](pdal::Dimension::Id id) { return ref.getFieldAs<double>(id); },
                [&](pdal::Dimension::Id id) { return ref.getFieldAs<float>(id); },
                point);
            return on_point(point);
        });

        // 固定容量表避免内存随点数线性增长。
        callback_filter.prepare(table);
        rgb_layout = inspectRgbLayout(*table.layout());
        if (!callback_filter.pipelineStreamable()) {
            last_error_ = "PDAL pipeline is not streamable";
            return false;
        }
        callback_filter.execute(table);
        return true;
    } catch (const std::exception& e) {
        last_error_ = std::string("PDAL streaming failed: ") + e.what();
        return false;
    }
#else
    (void)path;
    (void)on_point;
    last_error_ = "PDAL support was not built; install PDAL and reconfigure CMake to read las/laz/ply/pcd";
    return false;
#endif
}

void PdalPointReader::close() {
#ifdef INITIAL_VDB_BUILDER_WITH_PDAL
    view_.reset();
    reader_ = nullptr;
#endif
}

std::string PdalPointReader::formatName() const { return format_; }
std::string PdalPointReader::lastError() const { return last_error_; }

} // namespace initial_vdb_builder
