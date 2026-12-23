#pragma once
// One argument of a Windows command line (CreateProcess), quoted by the rules the
// C runtime of the started program splits it with: a quotation mark becomes \",
// backslashes count only in front of a quotation mark and are doubled there.

#include <string>

inline std::string winCmdArg(const std::string& s) {
    std::string o = "\"";
    size_t bs = 0;
    for (char c : s) {
        if (c == '\\') { bs++; o += c; continue; }
        if (c == '"') { o.append(bs + 1, '\\'); }
        bs = 0;
        o += c;
    }
    o.append(bs, '\\');   // in front of the closing quotation mark
    o += '"';
    return o;
}
