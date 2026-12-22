#pragma once
#include <cstddef>
#include <vector>
#include <cstring>
class Preferences {
public:
    static std::vector<unsigned char> data;
    bool begin(const char*,bool){return true;}
    void end(){}
    size_t getBytesLength(const char*){return data.size();}
    size_t getBytes(const char*,void* b,size_t n){if(n!=data.size())return 0;memcpy(b,data.data(),n);return n;}
    size_t putBytes(const char*,const void* b,size_t n){auto p=static_cast<const unsigned char*>(b);data.assign(p,p+n);return n;}
};
