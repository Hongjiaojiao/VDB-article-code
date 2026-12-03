// JSON 文件基础操作：
// 使用 JsonCpp 解析 JSON；写入时先生成同目录 .tmp 文件，再替换目标文件，
// 避免程序在写入中途退出时留下半截 metadata、manifest 或 update report。

#include "map_update/metadata/JsonFile.h"

#include <filesystem>
#include <fstream>

namespace map_update::JsonFile {

bool read(const std::string& path, Json::Value& root, std::string& error) {
    std::ifstream in(path);
    if (!in) {
        error = "failed to open JSON: " + path;
        return false;
    }
    Json::CharReaderBuilder builder;
    return Json::parseFromStream(builder, in, &root, &error);
}

bool writeAtomic(const std::string& path, const Json::Value& root, std::string& error) {
    const std::filesystem::path target(path);
    const std::filesystem::path tmp = target.string() + ".tmp";
    std::error_code ec;
    std::filesystem::create_directories(target.parent_path(), ec);
    {
        std::ofstream out(tmp);
        if (!out) {
            error = "failed to open temporary JSON: " + tmp.string();
            return false;
        }
        Json::StreamWriterBuilder builder;
        builder["indentation"] = "  ";
        builder["precision"] = 17;
        std::unique_ptr<Json::StreamWriter> writer(builder.newStreamWriter());
        writer->write(root, &out);
        out << '\n';
        if (!out) {
            error = "failed to write temporary JSON: " + tmp.string();
            return false;
        }
    }
    // 同文件系统 rename 通常是原子操作；部分平台不允许覆盖时先移除旧目标再重试。
    std::filesystem::rename(tmp, target, ec);
    if (ec) {
        std::filesystem::remove(target, ec);
        ec.clear();
        std::filesystem::rename(tmp, target, ec);
    }
    if (ec) {
        error = "failed to replace JSON: " + ec.message();
        return false;
    }
    return true;
}

} // namespace map_update::JsonFile
