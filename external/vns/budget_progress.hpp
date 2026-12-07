#pragma once
#include <fstream>
#include <filesystem>
#include <sstream>
#include <iomanip>
namespace budget {
inline double progress() {return std::clamp(eq::elapsed()/eq::seconds,0.0,1.0);}
inline void write(const std::string& fields) {
 const char* name=std::getenv("EQ_PROGRESS");if(!name)return;
 std::filesystem::path path(name),temp=path;temp+=".tmp";
 std::ostringstream line;line<<std::setprecision(17)<<"{\"elapsed\":"<<eq::elapsed()<<","<<fields<<"}\n";
 std::ofstream out(temp);out<<line.str();
 out.close();if(!out)throw std::runtime_error("progress write failed");std::filesystem::rename(temp,path);
 std::ofstream history(path.parent_path()/"STAGE_HISTORY.jsonl",std::ios::app);history<<line.str();
}
}
