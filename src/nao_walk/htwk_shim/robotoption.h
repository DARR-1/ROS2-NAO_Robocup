#pragma once

#include <memory>
#include <string>
#include <vector>

namespace NaoControl
{
class Option
{
public:
    virtual ~Option() = default;
};

class FloatOption : public Option
{
public:
    FloatOption(const std::string &, float *, float, float, float) {}
};

class OptionSet
{
public:
    explicit OptionSet(const std::string &name) : name_(name) {}

    void addOption(Option *option)
    {
        options_.emplace_back(option);
    }

    const std::string &name() const
    {
        return name_;
    }

private:
    std::string name_;
    std::vector<std::unique_ptr<Option>> options_;
};

class RobotOption
{
public:
    static RobotOption &instance()
    {
        static RobotOption singleton;
        return singleton;
    }

    void addOptionSet(OptionSet *set)
    {
        sets_.emplace_back(set);
    }

private:
    RobotOption() = default;

    std::vector<std::unique_ptr<OptionSet>> sets_;
};
}
