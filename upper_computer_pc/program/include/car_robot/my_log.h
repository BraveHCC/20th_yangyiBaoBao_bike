#ifndef MY_LOG 
#define MY_LOG 

#include <iostream>
#include <sstream>
#include <string>
#include <cstdarg>
#include <cstdio>

// 辅助函数
template<typename T>
std::string ToString(const T& value) {
    std::ostringstream oss;
    oss << value;
    return oss.str();
}

// 打印键值对
inline void PrintArgPairs(std::ostream&) {}

template<typename T1, typename T2, typename... Rest>
void PrintArgPairs(std::ostream& os, const std::string& name, const T1& value, const Rest&... rest) {
    os << name << " : " << ToString(value);
    if constexpr (sizeof...(rest) > 0)
        os << " | ";
    PrintArgPairs(os, rest...);
}

template<typename... Args>
void PrintArgs(const Args&... args) {
    std::ostringstream oss;
    PrintArgPairs(oss, args...);
    std::cout << oss.str() << std::endl;
}

// --- 宏魔法区 ---
#define EXPAND(x) x
#define GET_MACRO(_1,_2,_3,_4,_5,_6,_7,_8,_9,NAME,...) NAME

#define LOG_ARGS_1(x1)           PrintArgs(#x1, x1)
#define LOG_ARGS_2(x1,x2)        PrintArgs(#x1, x1, #x2, x2)
#define LOG_ARGS_3(x1,x2,x3)     PrintArgs(#x1, x1, #x2, x2, #x3, x3)
#define LOG_ARGS_4(x1,x2,x3,x4)  PrintArgs(#x1, x1, #x2, x2, #x3, x3, #x4, x4)
#define LOG_ARGS_5(x1,x2,x3,x4,x5) PrintArgs(#x1, x1, #x2, x2, #x3, x3, #x4, x4, #x5, x5)
#define LOG_ARGS_6(x1,x2,x3,x4,x5,x6) PrintArgs(#x1, x1, #x2, x2, #x3, x3, #x4, x4, #x5, x5, #x6, x6)
#define LOG_ARGS_7(x1,x2,x3,x4,x5,x6,x7) PrintArgs(#x1, x1, #x2, x2, #x3, x3, #x4, x4, #x5, x5, #x6, x6, #x7, x7)
#define LOG_ARGS_8(x1,x2,x3,x4,x5,x6,x7,x8) PrintArgs(#x1, x1, #x2, x2, #x3, x3, #x4, x4, #x5, x5, #x6, x6, #x7, x7, #x8, x8)
#define LOG_ARGS_9(x1,x2,x3,x4,x5,x6,x7,x8,x9) PrintArgs(#x1, x1, #x2, x2, #x3, x3, #x4, x4, #x5, x5, #x6, x6, #x7, x7, #x8, x8, #x9, x9)

#define LOG_ARGS(...) EXPAND(GET_MACRO(__VA_ARGS__, \
    LOG_ARGS_9, LOG_ARGS_8, LOG_ARGS_7, LOG_ARGS_6, \
    LOG_ARGS_5, LOG_ARGS_4, LOG_ARGS_3, LOG_ARGS_2, LOG_ARGS_1)(__VA_ARGS__))

// ---------------- 颜色控制区 ----------------
#define COLOR_RESET         "\033[0m"
#define COLOR_BRIGHT_RED    "\033[1;31m"
#define COLOR_BRIGHT_YELLOW "\033[1;33m"
#define COLOR_BRIGHT_BLUE   "\033[1;34m"

// ---------------- 基础实现 ----------------
inline void LogBase(FILE* stream, const char* color, const char* level, const char* department,
                    const char* file, int line, const char* fmt, va_list args)
{
    char buffer[1024];
    vsnprintf(buffer, sizeof(buffer), fmt, args);
    fprintf(stream, "%s[%s] [%s] (%s)%s\n", color, level, department, buffer, COLOR_RESET);
    fprintf(stream, "    -> at %s:%d\n", file, line);
}

// ---------------- LOG_INFO ----------------
inline void LogInfoImpl(const char* department, const char* file, int line, const char* fmt, ...) {
    va_list args;
    va_start(args, fmt);
    LogBase(stdout, COLOR_BRIGHT_BLUE, "INFO", department, file, line, fmt, args);
    va_end(args);
}
#define LOG_INFO(department, fmt, ...) \
    LogInfoImpl(department, __FILE__, __LINE__, fmt, ##__VA_ARGS__)

// ---------------- LOG_WARNING ----------------
inline void LogWarningImpl(const char* department, const char* file, int line, const char* fmt, ...) {
    va_list args;
    va_start(args, fmt);
    LogBase(stdout, COLOR_BRIGHT_YELLOW, "WARNING", department, file, line, fmt, args);
    va_end(args);
}
#define LOG_WARNING(department, fmt, ...) \
    LogWarningImpl(department, __FILE__, __LINE__, fmt, ##__VA_ARGS__)

// ---------------- LOG_ERROR ----------------
inline void LogErrorImpl(const char* department, const char* file, int line, const char* fmt, ...) {
    va_list args;
    va_start(args, fmt);
    LogBase(stderr, COLOR_BRIGHT_RED, "ERROR", department, file, line, fmt, args);
    va_end(args);
}
#define LOG_ERROR(department, fmt, ...) \
    LogErrorImpl(department, __FILE__, __LINE__, fmt, ##__VA_ARGS__)

#endif
