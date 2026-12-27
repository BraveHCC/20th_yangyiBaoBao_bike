#pragma once
#include <string>
#include <unordered_map>

class YAMLValue
{
public:
    YAMLValue() = default;
    YAMLValue(const std::string& v) : value(v) {}

    bool AsInt(int* out) const;
    bool AsDouble(double* out) const;
    bool AsBool(bool* out) const;
    bool AsString(std::string* out) const;

private:
    std::string value;
};

class SimpleYAML
{
public:
    bool Load(const std::string& path);
    bool LoadInt(const std::string& name, int& out) const;
    bool LoadDouble(const std::string& name, double& out) const;
    bool LoadBool(const std::string& name,bool& out) const;
    bool LoadString(const std::string& name, std::string& out) const;
private:
    std::unordered_map<std::string, YAMLValue> map;
    static std::string Trim(const std::string& s);
};

class SimpleYAMLServer{

};
