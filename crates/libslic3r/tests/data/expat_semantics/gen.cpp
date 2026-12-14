// R1038: what the pinned engine's XML reader (expat, as Format/bbs_3mf.cpp and Format/3mf.cpp drive it:
// XML_ParserCreate(nullptr), XML_SetElementHandler, XML_SetCharacterDataHandler, XML_Parse(..., is_final = 1),
// XML_GetErrorCode / XML_ErrorString / XML_GetCurrentLineNumber) reports for crafted documents: attribute-value
// normalisation, character references, entities, line ends in character data, CDATA, nesting, UTF-8, and the error
// strings and lines of malformed documents, and internal entities declared in the DTD (the engine leaves
// XML_SetEntityDeclHandler / XML_SetExternalEntityRefHandler null, so expat expands them). One line per event, every string hex-encoded; consecutive character
// data merged (expat may hand it over in pieces; the engine's handlers append). Built with slicer_cli's compile flags
// and link line (target/parity-tools/build.sh), which links libexpat.
#include <cstdio>
#include <string>
#include <vector>
#include <expat.h>

static std::string hex(const std::string &s) {
    static const char *d = "0123456789abcdef";
    std::string o;
    for (unsigned char c : s) { o += d[c >> 4]; o += d[c & 15]; }
    return o.empty() ? "-" : o;
}
struct State { std::string pending; bool has_pending = false; };
static void flush(State &st) { if (st.has_pending) { std::printf(" C:%s", hex(st.pending).c_str()); st.pending.clear(); st.has_pending = false; } }
static void XMLCALL on_start(void *ud, const char *name, const char **atts) {
    State &st = *static_cast<State *>(ud); flush(st);
    std::printf(" S:%s", hex(name).c_str());
    for (int i = 0; atts[i] != nullptr; i += 2) std::printf("|%s=%s", hex(atts[i]).c_str(), hex(atts[i + 1]).c_str());
}
static void XMLCALL on_end(void *ud, const char *name) { State &st = *static_cast<State *>(ud); flush(st); std::printf(" E:%s", hex(name).c_str()); }
static void XMLCALL on_chars(void *ud, const XML_Char *s, int len) { State &st = *static_cast<State *>(ud); st.pending.append(s, len); st.has_pending = true; }

int main() {
    const std::vector<std::string> docs = {
        "<a v=\"x\ty\nz\r\nw\rq\"/>",
        "<a v=\"x&#9;y&#10;z&#13;w&#x20;e\"/>",
        "<a v=\"&amp;&lt;&gt;&quot;&apos;\">&amp;&lt;&gt;&quot;&apos;</a>",
        "<a>l1\r\nl2\rl3\nl4</a>",
        "<a><![CDATA[x<y & z\r\nw]]></a>",
        "<a>&#x41;&#66;&#x00e9;</a>",
        "<r><o id=\"1\">t1<m k='v' j=\"w\"/>t2</o>\n<o id=\"2\"/></r>",
        "<a>&foo;</a>",
        "<a></b>",
        "<a/><b/>",
        "<?xml version=\"1.0\" encoding=\"UTF-8\"?>\n<!-- c -->\n<?pi x?>\n<a b=\"1\"/>",
        "",
        "<a x=\"1\" x=\"2\"/>",
        "<a>\xc3\xa9\xe2\x82\xac</a>",
        "<a>\n<b>\n<c></d>\n</b></a>",
        "<metadata key=\"Title\">  spaced \t text  </metadata>",
        "<!DOCTYPE a [<!ENTITY foo \"bar\"><!ENTITY q 'x&amp;y'>]><a v=\"&foo;-&q;\">&foo;&q;</a>",
        "<!DOCTYPE a [<!ENTITY foo \"bar\">]><a>&baz;</a>",
    };
    for (size_t i = 0; i < docs.size(); ++i) {
        XML_Parser p = XML_ParserCreate(nullptr);
        State st;
        XML_SetUserData(p, &st);
        XML_SetElementHandler(p, on_start, on_end);
        XML_SetCharacterDataHandler(p, on_chars);
        std::printf("%zu", i);
        if (XML_Parse(p, docs[i].data(), int(docs[i].size()), 1) == XML_STATUS_ERROR) {
            flush(st);
            std::printf(" ERR:%s:%lu", hex(XML_ErrorString(XML_GetErrorCode(p))).c_str(), (unsigned long) XML_GetCurrentLineNumber(p));
        } else
            flush(st);
        std::printf("\n");
        XML_ParserFree(p);
    }
    return 0;
}
