#include "car_robot/yaml_reader.h"
#include <fstream>
#include <sstream>
#include <algorithm>
#include <cctype>
#include "my_log.h"

std::string SimpleYAML::Trim(const std::string& s)
{
    const char* ws = " \t\r\n";
    size_t b = s.find_first_not_of(ws);
    size_t e = s.find_last_not_of(ws);
    if (b == std::string::npos) return "";
    return s.substr(b, e - b + 1);
}

bool SimpleYAML::Load(const std::string& path)
{
    std::ifstream file(path);
    if (!file.is_open()) return false;

    std::string line;
    while (std::getline(file, line)) 
    {
        line = Trim(line);
        if (line.empty() || line[0] == '#') continue;

        size_t pos = line.find(':');
        if (pos == std::string::npos) continue;

        std::string key = Trim(line.substr(0, pos));
        std::string val = Trim(line.substr(pos + 1));

        // 删除引号（安全版）
        if (val.size() >= 2)
        {
            if ((val.front() == '"' && val.back() == '"') ||
                (val.front() == '\'' && val.back() == '\''))
            {
                val = val.substr(1, val.size() - 2);
            }
        }

        map[key] = YAMLValue(val);
    }

    return true;
}

// ---------- 类型转换 ----------

bool YAMLValue::AsInt(int* out) const
{
    if (!out) return false;
    try {
        *out = std::stoi(value);
        return true;
    } catch (...) { 
        return false; 
    }
}

bool YAMLValue::AsDouble(double* out) const
{
    if (!out) return false;
    try {
        *out = std::stod(value);
        return true;
    } catch (...) { return false; }
}

bool YAMLValue::AsBool(bool* out) const
{
    if (!out) return false;
    std::string v = value;
    std::transform(v.begin(), v.end(), v.begin(), ::tolower);
    if (v == "true" || v == "1" || v == "yes" || v == "on") {
        *out = true;  return true;
    }
    if (v == "false" || v == "0" || v == "no" || v == "off") {
        *out = false; return true;
    }
    return false;
}

bool YAMLValue::AsString(std::string* out) const
{
    if (!out) return false;
    *out = value;
    return true;
}

bool SimpleYAML::LoadInt(const std::string& name, int& out) const{
    auto it = map.find(name);
    if(it == map.end()){
        LOG_ERROR("SimpleYAML::LoadInt","cant find key %s", name.c_str());
        return false;
    }

    if(!it->second.AsInt(&out)){
        LOG_ERROR("SimpleYAML::LoadInt","error type value %s", name.c_str());
        return false;
    }
    return true;
}
bool SimpleYAML::LoadDouble(const std::string& name, double& out) const{
    auto it = map.find(name);
    if(it == map.end()){
        LOG_ERROR("SimpleYAML::LoadDouble","cant find key %s", name.c_str());
        return false;
    }

    if(!it->second.AsDouble(&out)){
        LOG_ERROR("SimpleYAML::LoadDouble","error type value %s", name.c_str()); 
        return false;
    }
    return true;

}

bool SimpleYAML::LoadBool(const std::string& name,bool& out) const{
    auto it = map.find(name);
    if(it == map.end()){
        LOG_ERROR("SimpleYAML::LoadBool","cant find key %s", name.c_str());
        return false;
    }

    if(!it->second.AsBool(&out)){
        LOG_ERROR("SimpleYAML::LoadBool","error type value %s", name.c_str());
        return false;
    }
    return true;
}
bool SimpleYAML::LoadString(const std::string& name, std::string& out) const{
    auto it = map.find(name);
    if(it == map.end()){
        LOG_ERROR("SimpleYAML::LoadString","cant find key %s", name.c_str());
        return false;
    }
    if(!it->second.AsString(&out)){
        LOG_ERROR("SimpleYAML::AsString","error type value %s", name.c_str());
        return false;
    }
    return true;
}