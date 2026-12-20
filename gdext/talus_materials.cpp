// This Source Code Form is subject to the terms of the
// Mozilla Public License, v. 2.0. If a copy of the MPL was
// not distributed with this file, You can obtain one at https://mozilla.org/MPL/2.0/.

#include "talus_materials.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <map>
#include <regex>
#include <set>

#include <godot_cpp/classes/base_material3d.hpp>
#include <godot_cpp/classes/image.hpp>
#include <godot_cpp/classes/project_settings.hpp>
#include <godot_cpp/classes/resource_loader.hpp>
#include <godot_cpp/classes/shader.hpp>
#include <godot_cpp/classes/shader_include.hpp>

namespace godot::talus_materials {

namespace {

// how deep #include may nest before it is taken for a loop
constexpr int MAX_INCLUDE_DEPTH = 8;
// a mask larger than this a side is not read (texels)
constexpr int MAX_MASK_SIDE = 8192;
// the side an albedo texture is averaged at (texels)
constexpr int ALBEDO_AVERAGE_SIDE = 64;
// what a material is taken to be on average with nothing to say otherwise (linear)
constexpr float DEFAULT_ALBEDO = 0.5f;
constexpr uint32_t BITS_PER_WORD = 32;

std::string utf8(const String &p_s) {
	return std::string(p_s.utf8().get_data());
}

std::string trimmed(const std::string &p_s) {
	const size_t a = p_s.find_first_not_of(" \t\r\n");
	if (a == std::string::npos) {
		return "";
	}
	return p_s.substr(a, p_s.find_last_not_of(" \t\r\n") - a + 1);
}

bool starts_with(const std::string &p_s, const std::string &p_prefix) {
	return p_s.compare(0, p_prefix.size(), p_prefix) == 0;
}

// ---- reading a shader ----

std::string strip_comments(const std::string &p_code) {
	std::string out;
	for (size_t i = 0; i < p_code.size(); ++i) {
		if (p_code.compare(i, 2, "//") == 0) {
			i = p_code.find('\n', i);
			if (i == std::string::npos) {
				break;
			}
			out += '\n';
			continue;
		}
		if (p_code.compare(i, 2, "/*") == 0) {
			const size_t end = p_code.find("*/", i + 2);
			i = end == std::string::npos ? p_code.size() : end + 1;
			out += ' ';
			continue;
		}
		out += p_code[i];
	}
	return out;
}

std::string expand_includes(const std::string &p_code, int p_depth) {
	if (p_depth > MAX_INCLUDE_DEPTH) {
		return "";
	}
	static const std::regex include(R"re(^\s*#include\s+"([^"]+)"\s*$)re");
	std::string out;
	size_t from = 0;
	while (from <= p_code.size()) {
		size_t end = p_code.find('\n', from);
		end = end == std::string::npos ? p_code.size() : end;
		const std::string line = p_code.substr(from, end - from);
		std::smatch m;
		if (std::regex_match(line, m, include)) {
			Ref<ShaderInclude> inc = ResourceLoader::get_singleton()->load(String(m[1].str().c_str()));
			out += inc.is_valid() ? expand_includes(utf8(inc->get_code()), p_depth + 1) : "";
		} else {
			out += line;
		}
		out += '\n';
		from = end + 1;
	}
	return out;
}

// A top-level part of a shader: a directive, mode, declaration, struct or function.
struct Item {
	enum Kind {
		DIRECTIVE,
		MODE,
		UNIFORM,
		VARYING,
		CONST,
		STRUCT,
		FUNCTION,
		OTHER,
	};
	Kind kind = OTHER;
	std::string text; // as written
	std::string name;
	std::string type; // a uniform's or varying's
	std::string value; // a uniform's default, as written
	std::string body; // a function's, between its braces
	bool global = false; // a global uniform
};

bool identifier_char(char p_c) {
	return std::isalnum(static_cast<unsigned char>(p_c)) || p_c == '_';
}

// the identifiers of p_text, in order (but members: those after a '.')
std::vector<std::pair<size_t, size_t>> identifiers(const std::string &p_text) {
	std::vector<std::pair<size_t, size_t>> out;
	for (size_t i = 0; i < p_text.size();) {
		const bool starts = std::isalpha(static_cast<unsigned char>(p_text[i])) || p_text[i] == '_';
		const bool after_digit = i > 0 && (std::isdigit(static_cast<unsigned char>(p_text[i - 1])) || p_text[i - 1] == '.');
		if (!starts || after_digit) {
			++i;
			continue;
		}
		size_t end = i;
		while (end < p_text.size() && identifier_char(p_text[end])) {
			++end;
		}
		const bool member = i > 0 && p_text[i - 1] == '.';
		if (!member) {
			out.push_back({ i, end - i });
		}
		i = end;
	}
	return out;
}

std::set<std::string> identifier_set(const std::string &p_text) {
	std::set<std::string> out;
	for (const auto &[at, length] : identifiers(p_text)) {
		out.insert(p_text.substr(at, length));
	}
	return out;
}

// p_text with each identifier in p_names replaced
std::string renamed(const std::string &p_text, const std::map<std::string, std::string> &p_names) {
	std::string out;
	size_t from = 0;
	for (const auto &[at, length] : identifiers(p_text)) {
		const auto it = p_names.find(p_text.substr(at, length));
		if (it == p_names.end()) {
			continue;
		}
		out += p_text.substr(from, at - from) + it->second;
		from = at + length;
	}
	return out + p_text.substr(from);
}

// the words of a declaration before its first ':', '=', '[' or ';'
std::vector<std::string> head_words(const std::string &p_text) {
	const std::string head = p_text.substr(0, p_text.find_first_of(":=[;("));
	std::vector<std::string> words;
	for (const auto &[at, length] : identifiers(head)) {
		words.push_back(head.substr(at, length));
	}
	return words;
}

void classify_declaration(Item &r_item) {
	const std::string t = trimmed(r_item.text);
	std::vector<std::string> words = head_words(t);
	if (words.empty()) {
		return;
	}
	const std::string &first = words[0];
	if (first == "shader_type" || first == "render_mode" || first == "stencil_mode") {
		r_item.kind = Item::MODE;
	} else if (first == "uniform" || ((first == "global" || first == "instance") && words.size() > 1 && words[1] == "uniform")) {
		r_item.kind = Item::UNIFORM;
		r_item.global = first == "global";
		const size_t eq = t.find('=');
		r_item.value = eq == std::string::npos ? "" : trimmed(t.substr(eq + 1, t.rfind(';') - eq - 1));
	} else if (first == "varying") {
		r_item.kind = Item::VARYING;
	} else if (first == "const") {
		r_item.kind = Item::CONST;
	} else {
		return;
	}
	r_item.name = words.back();
	r_item.type = words.size() > 1 ? words[words.size() - 2] : "";
}

// The shader's top-level items, in order.
std::vector<Item> split_items(const std::string &p_code) {
	std::vector<Item> items;
	std::string current;
	int depth = 0;
	bool in_struct = false;
	const auto finish = [&](Item::Kind p_kind) {
		Item item;
		item.kind = p_kind;
		item.text = current;
		current.clear();
		if (p_kind == Item::FUNCTION) {
			const std::vector<std::string> words = head_words(item.text);
			item.name = words.empty() ? "" : words.back();
			const size_t open = item.text.find('{'), close = item.text.rfind('}');
			item.body = item.text.substr(open + 1, close - open - 1);
		} else if (p_kind == Item::STRUCT) {
			const std::vector<std::string> words = head_words(item.text.substr(item.text.find("struct")));
			item.name = words.size() > 1 ? words[1] : "";
		} else if (p_kind == Item::OTHER) {
			classify_declaration(item);
		}
		if (!trimmed(item.text).empty()) {
			items.push_back(item);
		}
	};
	for (size_t i = 0; i < p_code.size(); ++i) {
		const char c = p_code[i];
		if (depth == 0 && c == '#' && trimmed(current).empty()) {
			const size_t end = p_code.find('\n', i);
			current = p_code.substr(i, (end == std::string::npos ? p_code.size() : end) - i);
			finish(Item::DIRECTIVE);
			i = end == std::string::npos ? p_code.size() : end;
			continue;
		}
		current += c;
		if (c == '{') {
			in_struct = depth == 0 ? starts_with(trimmed(current), "struct") : in_struct;
			++depth;
		} else if (c == '}') {
			--depth;
			if (depth == 0 && !in_struct) {
				finish(Item::FUNCTION);
			}
		} else if (c == ';' && depth == 0) {
			finish(in_struct ? Item::STRUCT : Item::OTHER);
			in_struct = false;
		}
	}
	return items;
}

const Item *find_function(const std::vector<Item> &p_items, const std::string &p_name) {
	for (const Item &i : p_items) {
		if (i.kind == Item::FUNCTION && i.name == p_name) {
			return &i;
		}
	}
	return nullptr;
}

bool is_shader_material(const Ref<Material> &p_material) {
	return Object::cast_to<ShaderMaterial>(p_material.ptr()) != nullptr;
}

std::vector<std::string> render_modes(const std::vector<Item> &p_items) {
	std::vector<std::string> out;
	for (const Item &i : p_items) {
		if (i.kind != Item::MODE || !starts_with(trimmed(i.text), "render_mode")) {
			continue;
		}
		for (const auto &[at, length] : identifiers(i.text)) {
			const std::string word = i.text.substr(at, length);
			if (word != "render_mode") {
				out.push_back(word);
			}
		}
	}
	return out;
}

// A uniform's value: a global's as the project declares it, a material's
// as the material holds it; nil where neither says (its default as written
// stands). Read from the resources: the rendering server's getters stall
// its thread and are for the editor only.
Variant uniform_value(const Ref<Material> &p_material, const Item &p_uniform) {
	const String name(p_uniform.name.c_str());
	if (p_uniform.global) {
		const Variant declared = ProjectSettings::get_singleton()->get_setting("shader_globals/" + name);
		return declared.get_type() == Variant::DICTIONARY ? Dictionary(declared).get("value", Variant()) : Variant();
	}
	ShaderMaterial *sm = Object::cast_to<ShaderMaterial>(p_material.ptr());
	return sm ? sm->get_shader_parameter(name) : Variant();
}

// ---- GLSL literals ----

std::string float_literal(double p_x) {
	char buffer[64];
	std::snprintf(buffer, sizeof(buffer), "%.9g", p_x);
	std::string s = buffer;
	if (s.find_first_of(".eEn") == std::string::npos) {
		s += ".0";
	}
	return s;
}

std::string vector_literal(const char *p_type, std::initializer_list<double> p_values) {
	std::string s = std::string(p_type) + "(";
	bool first = true;
	for (double x : p_values) {
		s += (first ? "" : ", ") + float_literal(x);
		first = false;
	}
	return s + ")";
}

// p_value as a GLSL literal of p_type (empty if it has no such form);
// source colours as the shader sees them, linear
std::string glsl_literal(const Variant &p_value, const std::string &p_type, bool p_source_color) {
	switch (p_value.get_type()) {
		case Variant::BOOL:
			return bool(p_value) ? "true" : "false";
		case Variant::INT:
			return p_type == "float" ? float_literal(double(int64_t(p_value))) : std::to_string(int64_t(p_value)) + (p_type == "uint" ? "u" : "");
		case Variant::FLOAT:
			return p_type == "int" ? std::to_string(int64_t(double(p_value))) : float_literal(double(p_value));
		case Variant::VECTOR2: {
			const Vector2 v = p_value;
			return vector_literal("vec2", { v.x, v.y });
		}
		case Variant::VECTOR3: {
			const Vector3 v = p_value;
			return vector_literal("vec3", { v.x, v.y, v.z });
		}
		case Variant::VECTOR4: {
			const Vector4 v = p_value;
			return vector_literal("vec4", { v.x, v.y, v.z, v.w });
		}
		case Variant::COLOR: {
			Color c = p_value;
			c = p_source_color ? c.srgb_to_linear() : c;
			return p_type == "vec3" ? vector_literal("vec3", { c.r, c.g, c.b }) : vector_literal("vec4", { c.r, c.g, c.b, c.a });
		}
		default:
			return "";
	}
}

// ---- the vertex offset, compiled for the raster ----

// what a vertex() may read and Talus's raster gives it
const std::set<std::string> OFFSET_INPUTS = { "VERTEX", "NORMAL", "COLOR", "UV", "UV2", "TANGENT", "BINORMAL", "NODE_POSITION_WORLD", "TIME", "PI",
	"TAU", "E" };

bool is_builtin_name(const std::string &p_word) {
	if (p_word.empty() || !std::isupper(static_cast<unsigned char>(p_word[0]))) {
		return false;
	}
	return std::all_of(p_word.begin(), p_word.end(), [](char p_c) { return std::isupper(static_cast<unsigned char>(p_c)) || std::isdigit(static_cast<unsigned char>(p_c)) || p_c == '_'; });
}

// The items p_root reaches through its identifiers, p_root's dependencies first.
std::vector<const Item *> reached_items(const std::vector<Item> &p_items, const std::string &p_root) {
	std::map<std::string, const Item *> by_name;
	for (const Item &i : p_items) {
		if (!i.name.empty() && i.kind != Item::MODE && i.name != "vertex" && i.name != "fragment" && i.name != "light") {
			by_name[i.name] = &i;
		}
	}
	std::set<const Item *> reached;
	std::vector<std::string> work;
	for (const std::string &w : identifier_set(p_root)) {
		work.push_back(w);
	}
	while (!work.empty()) {
		const std::string w = work.back();
		work.pop_back();
		const auto it = by_name.find(w);
		if (it == by_name.end() || !reached.insert(it->second).second) {
			continue;
		}
		for (const std::string &next : identifier_set(it->second->text)) {
			work.push_back(next);
		}
	}
	std::vector<const Item *> out;
	for (const Item &i : p_items) {
		if (reached.count(&i)) {
			out.push_back(&i);
		}
	}
	return out;
}

// Godot's shading language constants, which GLSL lacks
const std::map<std::string, std::string> SHADING_CONSTANTS = { { "PI", "3.14159265358979" }, { "TAU", "6.28318530717959" },
	{ "E", "2.71828182845905" } };

// Material p_index's vertex() as m<p_index>_offset(...) and what it needs,
// or empty with r_warning.
std::string material_offset(const Ref<Material> &p_material, int p_index, std::string &r_warning) {
	const std::vector<Item> items = split_items(shader_source(p_material));
	const Item *vertex = find_function(items, "vertex");
	if (!vertex) {
		return "";
	}
	const std::string prefix = "m" + std::to_string(p_index) + "_";
	const std::vector<const Item *> needed = reached_items(items, vertex->body);
	std::map<std::string, std::string> names = SHADING_CONSTANTS;
	for (const Item *i : needed) {
		names[i->name] = prefix + i->name;
	}
	// everything it reads must be something the raster has
	std::string reached_text = vertex->body;
	for (const Item *i : needed) {
		reached_text += i->text;
	}
	for (const std::string &w : identifier_set(reached_text)) {
		if (is_builtin_name(w) && !OFFSET_INPUTS.count(w) && !names.count(w)) {
			r_warning += "material " + std::to_string(p_index) + "'s vertex() reads " + w + ", which Talus's raster doesn't have; it won't move\n";
			return "";
		}
	}
	std::string decls, locals;
	for (const Item *i : needed) {
		if (i->kind == Item::VARYING) {
			locals += "\t" + i->type + " " + prefix + i->name + ";\n";
			continue;
		}
		if (i->kind != Item::UNIFORM) {
			decls += renamed(i->text, names) + "\n";
			continue;
		}
		if (starts_with(i->type, "sampler") || starts_with(i->type, "isampler") || starts_with(i->type, "usampler")) {
			r_warning += "material " + std::to_string(p_index) + "'s vertex() samples " + i->name + "; it won't move\n";
			return "";
		}
		const Variant v = uniform_value(p_material, *i);
		std::string value = v.get_type() == Variant::NIL ? renamed(i->value, names) : glsl_literal(v, i->type, i->text.find("source_color") != std::string::npos);
		value = value.empty() ? i->type + "(0)" : value;
		decls += "const " + i->type + " " + prefix + i->name + " = " + value + ";\n";
	}
	std::string body = renamed(vertex->body, names);
	body = std::regex_replace(body, std::regex(R"(\breturn\s*;)"), "return VERTEX;");
	return decls + "vec3 " + prefix + "offset(vec3 VERTEX, vec3 NORMAL, vec4 COLOR, vec2 UV, vec2 UV2, vec3 NODE_POSITION_WORLD, float TIME) {\n" +
			"\tvec3 TANGENT = vec3(1.0, 0.0, 0.0);\n\tvec3 BINORMAL = vec3(0.0, 1.0, 0.0);\n" + locals + body + "\n\treturn VERTEX;\n}\n";
}

// ---- the material pass ----

// a fragment() local of a material pass standing for a Godot built-in
const std::map<std::string, std::string> VERTEX_BODY_NAMES = { { "VERTEX", "talus_vertex" }, { "NORMAL", "talus_vertex_normal" },
	{ "TANGENT", "talus_vertex_tangent" }, { "BINORMAL", "talus_vertex_binormal" }, { "COLOR", "talus_color" }, { "UV", "talus_uv" },
	{ "UV2", "talus_uv2" }, { "NODE_POSITION_WORLD", "talus_node" } };
// the coverage is the raster's: what fragment() says of it goes to locals
const std::map<std::string, std::string> FRAGMENT_BODY_NAMES = { { "VERTEX", "talus_view_position" }, { "VIEW", "talus_view_direction" },
	{ "COLOR", "talus_color" }, { "UV", "talus_uv" }, { "UV2", "talus_uv2" }, { "FRONT_FACING", "talus_front" },
	{ "NODE_POSITION_WORLD", "talus_node" }, { "NODE_POSITION_VIEW", "talus_node_view" }, { "ALPHA", "talus_alpha" },
	{ "ALPHA_SCISSOR_THRESHOLD", "talus_alpha_scissor" }, { "ALPHA_HASH_SCALE", "talus_alpha_hash" },
	{ "ALPHA_ANTIALIASING_EDGE", "talus_alpha_edge" }, { "ALPHA_TEXTURE_COORDINATE", "talus_alpha_coordinate" } };
// what a material pass has no value for: its one instance is the screen's triangle
const std::set<std::string> PASS_UNSUPPORTED = { "MODEL_MATRIX", "MODELVIEW_MATRIX", "MODEL_NORMAL_MATRIX", "INSTANCE_ID",
	"INSTANCE_CUSTOM", "VERTEX_ID", "POSITION", "CUSTOM0", "CUSTOM1", "CUSTOM2", "CUSTOM3", "BONE_INDICES", "BONE_WEIGHTS" };
// render modes of the material the pass can't keep (it is one triangle over
// the screen, depth tested, its coverage the raster's)
const std::set<std::string> DROPPED_MODES = { "cull_back", "cull_front", "cull_disabled", "depth_draw_opaque", "depth_draw_always",
	"depth_draw_never", "depth_test_disabled", "skip_vertex_transform", "world_vertex_coords", "depth_prepass_alpha", "alpha_to_coverage",
	"alpha_to_coverage_and_one", "motion_vectors_rigid" };

// a full-screen triangle (the pass's mesh holds clip-space corners)
const char *const PASS_VERTEX = R"(void vertex() {
	POSITION = vec4(VERTEX.xy, 1.0, 1.0);
}
)";

// the surface Talus resolved under the pixel, as the material's inputs;
// discards pixels of other materials, and everything in the depth prepass
// (Talus's surface is made after it). The view position from the depth,
// as Godot's own reconstruction from its depth buffer.
const char *const PASS_PRELUDE = R"(	if (IN_DEPTH_PREPASS) {
		discard;
	}
	ivec2 talus_pixel = ivec2(FRAGCOORD.xy);
	vec4 talus_normal = texelFetch(talus_normal_tex, talus_pixel, 0);
	if (abs(abs(talus_normal.w) - talus_material) > 0.5) {
		discard;
	}
	vec4 talus_model = texelFetch(talus_model_tex, talus_pixel, 0);
	vec4 talus_tangent = texelFetch(talus_tangent_tex, talus_pixel, 0);
	vec4 talus_uvs = texelFetch(talus_uv_tex, talus_pixel, 0);
	vec4 talus_clip = INV_PROJECTION_MATRIX * vec4(SCREEN_UV * 2.0 - 1.0, talus_model.w, 1.0);
	vec3 talus_view_position = talus_clip.xyz / talus_clip.w;
	vec3 talus_view_direction = normalize(-talus_view_position);
	bool talus_front = talus_normal.w > 0.0;
	vec3 talus_vertex = talus_model.xyz;
	vec3 talus_vertex_normal = texelFetch(talus_model_normal_tex, talus_pixel, 0).xyz;
	vec3 talus_vertex_tangent = vec3(1.0, 0.0, 0.0);
	vec3 talus_vertex_binormal = vec3(0.0, 1.0, 0.0);
	vec2 talus_uv = talus_uvs.xy;
	vec2 talus_uv2 = talus_uvs.zw;
	vec4 talus_uvs_dx = texelFetch(talus_uv_dx_tex, talus_pixel, 0);
	vec4 talus_uvs_dy = texelFetch(talus_uv_dy_tex, talus_pixel, 0);
	vec2 talus_uv_dx = talus_uvs_dx.xy, talus_uv2_dx = talus_uvs_dx.zw;
	vec2 talus_uv_dy = talus_uvs_dy.xy, talus_uv2_dy = talus_uvs_dy.zw;
	vec4 talus_color = texelFetch(talus_color_tex, talus_pixel, 0);
	vec3 talus_node = texelFetch(talus_node_tex, talus_pixel, 0).xyz;
	vec3 talus_node_view = (VIEW_MATRIX * vec4(talus_node, 1.0)).xyz;
	float talus_alpha = 1.0;
	float talus_alpha_scissor = 0.0;
	float talus_alpha_hash = 1.0;
	float talus_alpha_edge = 0.0;
	vec2 talus_alpha_coordinate = vec2(0.0);
)";

// Godot's own binormal is made from the normal before a back face turns it
const char *const PASS_SURFACE = R"(	NORMAL = talus_normal.xyz;
	TANGENT = talus_tangent.xyz;
	BINORMAL = cross(talus_front ? NORMAL : -NORMAL, TANGENT) * talus_tangent.w;
	LIGHT_VERTEX = talus_view_position;
	DEPTH = talus_model.w;
)";

// the arguments of the call whose '(' is at p_open, and r_close its ')'; empty if unbalanced
std::vector<std::string> call_arguments(const std::string &p_text, size_t p_open, size_t &r_close) {
	std::vector<std::string> args;
	int depth = 0;
	size_t start = p_open + 1;
	for (size_t i = p_open; i < p_text.size(); ++i) {
		const char c = p_text[i];
		if (c == '(' || c == '[') {
			++depth;
			continue;
		}
		if (c == ',' && depth == 1) {
			args.push_back(p_text.substr(start, i - start));
			start = i + 1;
			continue;
		}
		if ((c != ')' && c != ']') || --depth > 0) {
			continue;
		}
		args.push_back(p_text.substr(start, i - start));
		r_close = i;
		return args;
	}
	return {};
}

const std::set<std::string> LOCAL_TYPES = { "float", "vec2", "vec3", "vec4" };

// What each uv input and each local declared from them is one pixel over
// (along p_step: "dx" or "dy", the resolve's uv steps), in p_body's order.
std::map<std::string, std::string> uv_stepped(const std::string &p_body, const std::string &p_step) {
	std::map<std::string, std::string> stepped = { { "talus_uv", "(talus_uv + talus_uv_" + p_step + ")" },
		{ "talus_uv2", "(talus_uv2 + talus_uv2_" + p_step + ")" } };
	size_t from = 0;
	for (size_t end = p_body.find(';'); end != std::string::npos; from = end + 1, end = p_body.find(';', from)) {
		std::string statement = p_body.substr(from, end - from);
		statement = statement.substr(statement.find_last_of("{}") == std::string::npos ? 0 : statement.find_last_of("{}") + 1);
		const size_t equals = statement.find('=');
		const std::vector<std::string> words = head_words(statement);
		if (equals == std::string::npos || words.size() != 2 || !LOCAL_TYPES.count(words[0])) {
			continue;
		}
		const std::string init = statement.substr(equals + 1);
		const std::string moved = renamed(init, stepped);
		if (moved != init) {
			stepped[words[1]] = "(" + moved + ")";
		}
	}
	return stepped;
}

// analytic derivatives: each texture(sampler, coordinate) of
// p_body on a sampler2D of p_samplers whose coordinate follows the uvs
// samples with the coordinate's change one pixel across and down, from
// the triangle (the resolve's uv steps), not from neighbouring pixels,
// which in a material pass lie on other triangles.
std::string with_uv_gradients(const std::string &p_body, const std::set<std::string> &p_samplers) {
	const std::map<std::string, std::string> across = uv_stepped(p_body, "dx"), down = uv_stepped(p_body, "dy");
	std::string out;
	size_t from = 0;
	for (const auto &[at, length] : identifiers(p_body)) {
		if (at < from || p_body.compare(at, length, "texture") != 0) {
			continue;
		}
		const size_t open = p_body.find_first_not_of(" \t\r\n", at + length);
		size_t close = 0;
		const std::vector<std::string> args = open != std::string::npos && p_body[open] == '(' ? call_arguments(p_body, open, close) : std::vector<std::string>();
		if (args.size() != 2 || !p_samplers.count(trimmed(args[0]))) {
			continue;
		}
		const std::string &c = args[1];
		const std::string c_across = renamed(c, across);
		if (c_across == c) {
			continue; // not from the uvs: its own derivatives
		}
		out += p_body.substr(from, at - from) + "textureGrad(" + args[0] + ", " + c + ", " + c_across + " - (" + c + "), " + renamed(c, down) +
				" - (" + c + "))";
		from = close + 1;
	}
	return out + p_body.substr(from);
}

std::string pass_uniforms() {
	std::string out = "uniform float talus_material;\n";
	for (const char *name : SURFACE_UNIFORMS) {
		out += std::string("uniform sampler2D ") + name + " : filter_nearest;\n";
	}
	return out;
}

// what of p_items a material pass can't give, as warnings
String unsupported_in_pass(const std::vector<Item> &p_items, int p_index) {
	String warnings;
	std::set<std::string> reads;
	for (const Item &i : p_items) {
		const std::set<std::string> words = identifier_set(i.text);
		reads.insert(words.begin(), words.end());
	}
	for (const std::string &w : reads) {
		if (PASS_UNSUPPORTED.count(w)) {
			warnings += "Talus material " + itos(p_index) + " reads " + String(w.c_str()) + ", which its material pass doesn't have\n";
		}
	}
	return warnings;
}

// p_texture's image, decompressed, RGBA8, its first mip; null if it has none Talus can read
Ref<Image> readable_image(const Ref<Texture2D> &p_texture) {
	Ref<Image> image = p_texture.is_valid() ? p_texture->get_image() : Ref<Image>();
	if (image.is_null() || image->is_empty()) {
		return Ref<Image>();
	}
	image = image->duplicate();
	if (image->is_compressed() && image->decompress() != OK) {
		return Ref<Image>();
	}
	image->clear_mipmaps();
	image->convert(Image::FORMAT_RGBA8);
	const int64_t texels = int64_t(image->get_width()) * image->get_height();
	if (image->get_width() > MAX_MASK_SIDE || image->get_height() > MAX_MASK_SIDE || image->get_data().size() != texels * 4) {
		return Ref<Image>();
	}
	return image;
}

// the texture a ShaderMaterial's colour comes from: its first source_color sampler's
Ref<Texture2D> albedo_texture(const Ref<Material> &p_material) {
	ShaderMaterial *sm = Object::cast_to<ShaderMaterial>(p_material.ptr());
	if (!sm) {
		return Ref<Texture2D>();
	}
	for (const Item &i : split_items(shader_source(p_material))) {
		if (i.kind != Item::UNIFORM || i.type != "sampler2D" || i.text.find("source_color") == std::string::npos) {
			continue;
		}
		return sm->get_shader_parameter(String(i.name.c_str()));
	}
	return Ref<Texture2D>();
}

// p_texture's colour on average (linear) where p_mask covers, if it has one
Color average_of(const Ref<Texture2D> &p_texture, const Mask &p_mask) {
	Ref<Image> image = readable_image(p_texture);
	if (image.is_null()) {
		return Color(DEFAULT_ALBEDO, DEFAULT_ALBEDO, DEFAULT_ALBEDO);
	}
	image->resize(ALBEDO_AVERAGE_SIDE, ALBEDO_AVERAGE_SIDE, Image::INTERPOLATE_BILINEAR);
	double sum[3] = { 0.0, 0.0, 0.0 };
	int counted = 0;
	for (int y = 0; y < ALBEDO_AVERAGE_SIDE; ++y) {
		for (int x = 0; x < ALBEDO_AVERAGE_SIDE; ++x) {
			const Color c = image->get_pixel(x, y);
			if (p_mask.masked() && c.a < p_mask.threshold) {
				continue;
			}
			const Color linear = c.srgb_to_linear();
			sum[0] += linear.r;
			sum[1] += linear.g;
			sum[2] += linear.b;
			++counted;
		}
	}
	if (counted == 0) {
		return Color(DEFAULT_ALBEDO, DEFAULT_ALBEDO, DEFAULT_ALBEDO);
	}
	return Color(float(sum[0] / counted), float(sum[1] / counted), float(sum[2] / counted));
}

// p_mask's texels as bits (set where drawn), appended to r_bits; its first word
uint32_t append_mask_bits(const regolith::talus::AlphaMask &p_mask, std::vector<uint32_t> &r_bits) {
	const uint32_t first = uint32_t(r_bits.size());
	const size_t texels = p_mask.alpha.size();
	r_bits.resize(r_bits.size() + (texels + BITS_PER_WORD - 1) / BITS_PER_WORD, 0u);
	for (size_t t = 0; t < texels; ++t) {
		if (float(p_mask.alpha[t]) / 255.0f < p_mask.threshold) {
			continue;
		}
		r_bits[first + t / BITS_PER_WORD] |= 1u << (t % BITS_PER_WORD);
	}
	return first;
}

} // namespace

const char *const SURFACE_UNIFORMS[SURFACE_COUNT] = { "talus_model_tex", "talus_uv_tex", "talus_normal_tex", "talus_model_normal_tex",
	"talus_tangent_tex", "talus_color_tex", "talus_node_tex", "talus_uv_dx_tex", "talus_uv_dy_tex" };

std::string shader_source(const Ref<Material> &p_material) {
	ShaderMaterial *sm = Object::cast_to<ShaderMaterial>(p_material.ptr());
	if (!sm || sm->get_shader().is_null()) {
		return "";
	}
	return strip_comments(expand_includes(utf8(sm->get_shader()->get_code()), 0));
}

Mask mask_of(const Ref<Material> &p_material) {
	Mask mask;
	if (BaseMaterial3D *bm = Object::cast_to<BaseMaterial3D>(p_material.ptr())) {
		if (bm->get_transparency() == BaseMaterial3D::TRANSPARENCY_ALPHA_SCISSOR) {
			mask.texture = bm->get_texture(BaseMaterial3D::TEXTURE_ALBEDO);
			mask.threshold = bm->get_alpha_scissor_threshold();
		}
		return mask;
	}
	ShaderMaterial *sm = Object::cast_to<ShaderMaterial>(p_material.ptr());
	const std::vector<Item> items = split_items(shader_source(p_material));
	const Item *fragment = find_function(items, "fragment");
	if (!sm || !fragment) {
		return mask;
	}
	// ALPHA from a texture at UV (directly, or through a vec4 of it), cut at a threshold
	std::smatch m;
	const std::string &body = fragment->body;
	static const std::regex threshold_of(R"(ALPHA_SCISSOR_THRESHOLD\s*=\s*([\w.]+)\s*;)");
	static const std::regex alpha_of(R"(\bALPHA\s*=\s*(\w+)\.a\s*;)");
	static const std::regex alpha_texture(R"(\bALPHA\s*=\s*texture\s*\(\s*(\w+)\s*,\s*UV\s*\)\.a\s*;)");
	if (!std::regex_search(body, m, threshold_of)) {
		return mask;
	}
	const std::string threshold = m[1].str();
	std::string texture;
	if (std::regex_search(body, m, alpha_texture)) {
		texture = m[1].str();
	} else if (std::regex_search(body, m, alpha_of)) {
		const std::regex sampled("\\b" + m[1].str() + R"(\s*=\s*texture\s*\(\s*(\w+)\s*,\s*UV\s*\))");
		texture = std::regex_search(body, m, sampled) ? m[1].str() : "";
	}
	if (texture.empty()) {
		return mask;
	}
	mask.texture = sm->get_shader_parameter(String(texture.c_str()));
	if (std::isdigit(static_cast<unsigned char>(threshold[0])) || threshold[0] == '.') {
		mask.threshold = std::stof(threshold);
		return mask;
	}
	for (const Item &i : items) {
		if (i.kind != Item::UNIFORM || i.name != threshold) {
			continue;
		}
		const Variant v = uniform_value(p_material, i);
		mask.threshold = v.get_type() == Variant::NIL ? (i.value.empty() ? 0.0f : std::stof(i.value)) : float(double(v));
	}
	return mask;
}

bool alpha_mask(const Ref<Material> &p_material, regolith::talus::AlphaMask &r_mask, String &r_warning) {
	const Mask mask = mask_of(p_material);
	if (!mask.masked()) {
		return false;
	}
	Ref<Image> image = readable_image(mask.texture);
	if (image.is_null()) {
		r_warning += "Talus can't read the mask texture " + mask.texture->get_path() + "; drawn unmasked\n";
		return false;
	}
	const PackedByteArray rgba = image->get_data();
	r_mask.width = image->get_width();
	r_mask.height = image->get_height();
	r_mask.threshold = mask.threshold;
	r_mask.alpha.resize(size_t(r_mask.width) * size_t(r_mask.height));
	for (size_t t = 0; t < r_mask.alpha.size(); ++t) {
		r_mask.alpha[t] = rgba[int64_t(4 * t + 3)];
	}
	return true;
}

Color average_albedo(const Ref<Material> &p_material) {
	if (BaseMaterial3D *bm = Object::cast_to<BaseMaterial3D>(p_material.ptr())) {
		const Color tint = bm->get_albedo().srgb_to_linear();
		Ref<Texture2D> texture = bm->get_texture(BaseMaterial3D::TEXTURE_ALBEDO);
		return texture.is_valid() ? tint * average_of(texture, mask_of(p_material)) : tint;
	}
	return average_of(albedo_texture(p_material), mask_of(p_material));
}

RasterMaterials raster_materials(const std::vector<Ref<Material>> &p_materials, String &r_warnings) {
	RasterMaterials out;
	std::vector<bool> moves;
	std::string offset_warnings;
	out.offset_glsl = offset_glsl(p_materials, moves, offset_warnings);
	r_warnings += String(offset_warnings.c_str());
	out.entries.resize(p_materials.size());
	for (size_t i = 0; i < p_materials.size(); ++i) {
		RasterMaterials::Entry &e = out.entries[i];
		e.moves = moves[i] ? 1u : 0u;
		regolith::talus::AlphaMask mask;
		if (p_materials[i].is_null() || !alpha_mask(p_materials[i], mask, r_warnings)) {
			continue;
		}
		e.mask_offset = append_mask_bits(mask, out.mask_bits);
		e.mask_width = uint32_t(mask.width);
		e.mask_height = uint32_t(mask.height);
	}
	return out;
}

Ref<ShaderMaterial> plain_material(const Color &p_albedo) {
	Ref<Shader> shader;
	shader.instantiate();
	shader->set_code("shader_type spatial;\nuniform vec3 albedo : source_color;\nvoid fragment() {\n\tALBEDO = albedo;\n}\n");
	Ref<ShaderMaterial> material;
	material.instantiate();
	material->set_shader(shader);
	material->set_shader_parameter("albedo", p_albedo.linear_to_srgb());
	return material;
}

bool double_sided(const Ref<Material> &p_material) {
	if (BaseMaterial3D *bm = Object::cast_to<BaseMaterial3D>(p_material.ptr())) {
		return bm->get_cull_mode() == BaseMaterial3D::CULL_DISABLED;
	}
	const std::vector<std::string> modes = render_modes(split_items(shader_source(p_material)));
	return std::find(modes.begin(), modes.end(), "cull_disabled") != modes.end();
}

std::string offset_glsl(const std::vector<Ref<Material>> &p_materials, std::vector<bool> &r_moves, std::string &r_warnings) {
	std::string decls, cases;
	r_moves.assign(p_materials.size(), false);
	for (size_t i = 0; i < p_materials.size(); ++i) {
		const std::string code = p_materials[i].is_valid() ? material_offset(p_materials[i], int(i), r_warnings) : "";
		if (code.empty()) {
			continue;
		}
		r_moves[i] = true;
		decls += code;
		cases += "\tcase " + std::to_string(i) + "u:\n\t\treturn m" + std::to_string(i) + "_offset(p_vertex, p_normal, p_color, p_uv, p_uv2, p_node, p_time);\n";
	}
	return "// generated from the materials' vertex() (programmable raster)\nconst bool PROGRAMMABLE_RASTER = true;\n" + decls +
			"vec3 talus_material_offset(uint p_material, vec3 p_vertex, vec3 p_normal, vec4 p_color, vec2 p_uv, vec2 p_uv2, vec3 p_node, float p_time) {\n"
			"\tswitch (p_material) {\n" +
			cases + "\tdefault:\n\t\tbreak;\n\t}\n\treturn p_vertex;\n}\n";
}

Ref<ShaderMaterial> material_pass(const Ref<Material> &p_material, int p_index, String &r_error, String &r_warnings) {
	const std::vector<Item> items = split_items(shader_source(p_material));
	const Item *fragment = find_function(items, "fragment");
	const Item *vertex = find_function(items, "vertex");
	const Item *light = find_function(items, "light");
	if (items.empty()) {
		r_error = "Talus can't read the shader of material " + itos(p_index) + " (it needs a ShaderMaterial)";
		return Ref<ShaderMaterial>();
	}
	r_warnings += unsupported_in_pass(items, p_index);
	const std::set<std::string> light_reads = light ? identifier_set(light->body) : std::set<std::string>();
	std::string modes = "render_mode cull_disabled";
	for (const std::string &mode : render_modes(items)) {
		modes += DROPPED_MODES.count(mode) ? "" : ", " + mode;
	}
	std::string code = "shader_type spatial;\n" + modes + ";\n" + pass_uniforms();
	std::string varying_locals;
	for (const Item &i : items) {
		if (i.kind == Item::MODE || (i.kind == Item::FUNCTION && (i.name == "vertex" || i.name == "fragment"))) {
			continue;
		}
		// a varying light() doesn't read is a local of the pass's fragment()
		if (i.kind == Item::VARYING && !light_reads.count(i.name)) {
			varying_locals += "\t" + i.type + " " + i.name + ";\n";
			continue;
		}
		code += i.text + "\n";
	}
	code += PASS_VERTEX;
	code += "void fragment() {\n" + std::string(PASS_PRELUDE) + varying_locals;
	if (vertex) {
		code += "\t{\n" + renamed(vertex->body, VERTEX_BODY_NAMES) + "\n\t}\n";
	}
	code += PASS_SURFACE;
	if (fragment) {
		std::set<std::string> samplers;
		for (const Item &i : items) {
			if (i.kind == Item::UNIFORM && i.type == "sampler2D") {
				samplers.insert(i.name);
			}
		}
		code += "\t{\n" + with_uv_gradients(renamed(fragment->body, FRAGMENT_BODY_NAMES), samplers) + "\n\t}\n";
	}
	code += "}\n";
	Ref<Shader> shader;
	shader.instantiate();
	shader->set_code(String(code.c_str()));
	Ref<ShaderMaterial> pass;
	pass.instantiate();
	pass->set_shader(shader);
	// the material's parameters, as it has them now: as the resources
	// themselves (the rendering server's copy holds textures as bare RIDs,
	// which a material's sampler doesn't take, leaving its default)
	if (ShaderMaterial *sm = Object::cast_to<ShaderMaterial>(p_material.ptr())) {
		for (const Item &i : items) {
			if (i.kind != Item::UNIFORM || i.global) {
				continue;
			}
			const Variant v = sm->get_shader_parameter(String(i.name.c_str()));
			if (v.get_type() != Variant::NIL) {
				pass->set_shader_parameter(String(i.name.c_str()), v);
			}
		}
		pass->set_render_priority(sm->get_render_priority());
	}
	pass->set_shader_parameter("talus_material", float(p_index + 1));
	return pass;
}

} // namespace godot::talus_materials
