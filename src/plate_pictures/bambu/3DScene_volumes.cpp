// Parts of references/BambuStudio/src/slic3r/GUI/3DScene.cpp at 56a57d0, for
// the plate pictures: the GLVolumes the official command line loads
// (GLVolumeCollection::load_object_volume, BambuStudio.cpp 6736) and draws
// (GLVolume::simple_render, called by GLCanvas3D::_render_thumbnail_internal).
// Each block below is the upstream text of the lines it names. Left out: the
// desktop's draw and selection code, which needs the app (wxGetApp).
#include <GL/glew.h>

#include "slic3r/GUI/3DScene.hpp"
#include "slic3r/GUI/GLShader.hpp"
#include "slic3r/GUI/GLModel.hpp"
// slicer-cli: GUI_App.hpp, GUI_Colors.hpp, Camera.hpp, Plater.hpp and BitmapCache.hpp left out (wxWidgets).

#include "libslic3r/BuildVolume.hpp"
#include "libslic3r/Geometry.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/SLAPrint.hpp"
#include "libslic3r/Utils.hpp"
#include "libslic3r/QuadricEdgeCollapse.hpp"
#include "libslic3r/Log.hpp"

#include <assert.h>
#include <boost/log/trivial.hpp>
#include <boost/format.hpp>
#include <Eigen/Dense>

// 3DScene.cpp 46-96
#ifdef HAS_GLSAFE
void glAssertRecentCallImpl(const char* file_name, unsigned int line, const char* function_name)
{
#if defined(NDEBUG)
    // In release mode, only show OpenGL errors if sufficiently high loglevel.
    if (Slic3r::get_logging_level() < 5)
        return;
#endif // NDEBUG

    GLenum err = glGetError();
    if (err == GL_NO_ERROR)
        return;
    const char* sErr = 0;
    switch (err) {
    case GL_INVALID_ENUM:       sErr = "Invalid Enum";      break;
    case GL_INVALID_VALUE:      sErr = "Invalid Value";     break;
    // be aware that GL_INVALID_OPERATION is generated if glGetError is executed between the execution of glBegin and the corresponding execution of glEnd
    case GL_INVALID_OPERATION:  sErr = "Invalid Operation"; break;
    case GL_STACK_OVERFLOW:     sErr = "Stack Overflow";    break;
    case GL_STACK_UNDERFLOW:    sErr = "Stack Underflow";   break;
    case GL_OUT_OF_MEMORY:      sErr = "Out Of Memory";     break;
    default:                    sErr = "Unknown";           break;
    }
    BOOST_LOG_TRIVIAL(error) << "OpenGL error in " << file_name << ":" << line << ", function " << function_name << "() : " << (int)err << " - " << sErr;
    assert(false);
}
#endif // HAS_GLSAFE

float FullyTransparentMaterialThreshold  = 0.1f;
float FullTransparentModdifiedToFixAlpha = 0.3f;
const float BlackThreshold               = 0.2f;
std::array<float, 4> adjust_color_for_rendering(const std::array<float, 4> &colors)
{
   if (colors[3] < FullyTransparentMaterialThreshold) { // completely transparent
                std::array<float, 4> new_color;
                new_color[0] = 1;
                new_color[1] = 1;
                new_color[2] = 1;
                new_color[3] = FullTransparentModdifiedToFixAlpha;
                return new_color;
    }
    else if ((colors[0] < BlackThreshold) && (colors[1] < BlackThreshold) && (colors[2] < BlackThreshold)) { // black filament deal
        std::array<float, 4> new_color;
        new_color[0] = BlackThreshold;
        new_color[1] = BlackThreshold;
        new_color[2] = BlackThreshold;
        new_color[3] = colors[3];
        return new_color;
    }
    return colors;
}

// 3DScene.cpp 98-100
namespace Slic3r {

static std::map<const TriangleMesh*, std::set<GLVolume*>> g_mesh_volumes_map;

// 3DScene.cpp 151-355
#if ENABLE_SMOOTH_NORMALS
void GLIndexedVertexArray::load_mesh_full_shading(const TriangleMesh& mesh, bool smooth_normals)
#else
void GLIndexedVertexArray::load_mesh_full_shading(const TriangleMesh& mesh)
#endif // ENABLE_SMOOTH_NORMALS
{
    assert(triangle_indices.empty() && vertices_and_normals_interleaved_size == 0);
    assert(quad_indices.empty() && triangle_indices_size == 0);
    assert(vertices_and_normals_interleaved.size() % 6 == 0 && quad_indices_size == vertices_and_normals_interleaved.size());

#if ENABLE_SMOOTH_NORMALS
    if (smooth_normals) {
        TriangleMesh new_mesh(mesh);
        std::vector<stl_normal> normals;
        smooth_normals_corner(new_mesh, normals);
//        smooth_normals_vertex(new_mesh, normals);

        this->vertices_and_normals_interleaved.reserve(this->vertices_and_normals_interleaved.size() + 3 * 2 * new_mesh.its.vertices.size());
        for (size_t i = 0; i < new_mesh.its.vertices.size(); ++i) {
            const stl_vertex& v = new_mesh.its.vertices[i];
            const stl_normal& n = normals[i];
            this->push_geometry(v(0), v(1), v(2), n(0), n(1), n(2));
        }

        for (size_t i = 0; i < new_mesh.its.indices.size(); ++i) {
            const stl_triangle_vertex_indices& idx = new_mesh.its.indices[i];
            this->push_triangle(idx(0), idx(1), idx(2));
        }
    }
    else {
#endif // ENABLE_SMOOTH_NORMALS
        this->load_its_flat_shading(mesh.its);
#if ENABLE_SMOOTH_NORMALS
    }
#endif // ENABLE_SMOOTH_NORMALS
}

void GLIndexedVertexArray::load_its_flat_shading(const indexed_triangle_set &its)
{
    this->vertices_and_normals_interleaved.reserve(this->vertices_and_normals_interleaved.size() + 3 * 3 * 2 * its.indices.size());
    unsigned int vertices_count = 0;
    for (int i = 0; i < int(its.indices.size()); ++ i) {
        stl_triangle_vertex_indices face        = its.indices[i];
        stl_vertex                  vertex[3]   = { its.vertices[face[0]], its.vertices[face[1]], its.vertices[face[2]] };
        stl_vertex                  n           = face_normal_normalized(vertex);
        for (int j = 0; j < 3; ++j)
            this->push_geometry(vertex[j](0), vertex[j](1), vertex[j](2), n(0), n(1), n(2));
        this->push_triangle(vertices_count, vertices_count + 1, vertices_count + 2);
        vertices_count += 3;
    }
    BOOST_LOG_TRIVIAL(debug) << boost::format("this %1%, indices size %2%, vertices %3%, triangles %4% ")
            %this %its.indices.size() %this->vertices_and_normals_interleaved.size() %this->triangle_indices.size() ;
}

void GLIndexedVertexArray::finalize_geometry(bool opengl_initialized)
{
    assert(this->vertices_and_normals_interleaved_VBO_id == 0);
    assert(this->triangle_indices_VBO_id == 0);
    assert(this->quad_indices_VBO_id == 0);

	if (! opengl_initialized) {
		// Shrink the data vectors to conserve memory in case the data cannot be transfered to the OpenGL driver yet.
		this->shrink_to_fit();
		return;
	}

    BOOST_LOG_TRIVIAL(debug) << boost::format("this %1% ") %this;
    if (! this->vertices_and_normals_interleaved.empty()) {
        glsafe(::glGenBuffers(1, &this->vertices_and_normals_interleaved_VBO_id));
        glsafe(::glBindBuffer(GL_ARRAY_BUFFER, this->vertices_and_normals_interleaved_VBO_id));
        glsafe(::glBufferData(GL_ARRAY_BUFFER, this->vertices_and_normals_interleaved.size() * 4, this->vertices_and_normals_interleaved.data(), GL_STATIC_DRAW));
        glsafe(::glBindBuffer(GL_ARRAY_BUFFER, 0));
        this->vertices_and_normals_interleaved.clear();
    }
    if (! this->triangle_indices.empty()) {
        glsafe(::glGenBuffers(1, &this->triangle_indices_VBO_id));
        glsafe(::glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, this->triangle_indices_VBO_id));
        glsafe(::glBufferData(GL_ELEMENT_ARRAY_BUFFER, this->triangle_indices.size() * 4, this->triangle_indices.data(), GL_STATIC_DRAW));
        glsafe(::glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0));
        this->triangle_indices.clear();
    }
    if (! this->quad_indices.empty()) {
        glsafe(::glGenBuffers(1, &this->quad_indices_VBO_id));
        glsafe(::glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, this->quad_indices_VBO_id));
        glsafe(::glBufferData(GL_ELEMENT_ARRAY_BUFFER, this->quad_indices.size() * 4, this->quad_indices.data(), GL_STATIC_DRAW));
        glsafe(::glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0));
        this->quad_indices.clear();
    }
}

void GLIndexedVertexArray::release_geometry()
{
    if (this->vertices_and_normals_interleaved_VBO_id) {
        glsafe(::glDeleteBuffers(1, &this->vertices_and_normals_interleaved_VBO_id));
        this->vertices_and_normals_interleaved_VBO_id = 0;
    }
    if (this->triangle_indices_VBO_id) {
        glsafe(::glDeleteBuffers(1, &this->triangle_indices_VBO_id));
        this->triangle_indices_VBO_id = 0;
    }
    if (this->quad_indices_VBO_id) {
        glsafe(::glDeleteBuffers(1, &this->quad_indices_VBO_id));
        this->quad_indices_VBO_id = 0;
    }
    this->clear();
}

void GLIndexedVertexArray::render(const std::shared_ptr<GLShaderProgram>& shader) const
{
    assert(this->vertices_and_normals_interleaved_VBO_id != 0);
    assert(this->triangle_indices_VBO_id != 0 || this->quad_indices_VBO_id != 0);

    glsafe(::glBindBuffer(GL_ARRAY_BUFFER, this->vertices_and_normals_interleaved_VBO_id));

    int position_id = -1;
    int normal_id = -1;

    position_id = shader->get_attrib_location("v_position");
    if (position_id != -1) {
        glsafe(::glVertexAttribPointer(position_id, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (const void*)(3 * sizeof(float))));
        glsafe(::glEnableVertexAttribArray(position_id));
    }
    normal_id = shader->get_attrib_location("v_normal");
    if (normal_id != -1) {
        glsafe(::glVertexAttribPointer(normal_id, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), nullptr));
        glsafe(::glEnableVertexAttribArray(normal_id));
    }

    // Render using the Vertex Buffer Objects.
    if (this->triangle_indices_size > 0) {
        glsafe(::glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, this->triangle_indices_VBO_id));
        glsafe(::glDrawElements(GL_TRIANGLES, GLsizei(this->triangle_indices_size), GL_UNSIGNED_INT, nullptr));
        glsafe(glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0));
    }
    if (this->quad_indices_size > 0) {
        glsafe(::glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, this->quad_indices_VBO_id));
        glsafe(::glDrawElements(GL_QUADS, GLsizei(this->quad_indices_size), GL_UNSIGNED_INT, nullptr));
        glsafe(glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0));
    }

    if (position_id != -1) {
        glsafe(::glDisableVertexAttribArray(position_id));
    }
    if (normal_id != -1) {
        glsafe(::glDisableVertexAttribArray(normal_id));
    }

    glsafe(::glBindBuffer(GL_ARRAY_BUFFER, 0));
}

void GLIndexedVertexArray::render(
    const std::shared_ptr<GLShaderProgram>& shader,
    const std::pair<size_t, size_t>& tverts_range,
    const std::pair<size_t, size_t>& qverts_range) const
{
    if (0 == vertices_and_normals_interleaved_VBO_id) {
        if (!vertices_and_normals_interleaved.empty()) {
            BOOST_LOG_TRIVIAL(info) << boost::format("finalize_geometry");
            const_cast<GLIndexedVertexArray*>(this)->finalize_geometry(true);
        }
    }
    if (0 == vertices_and_normals_interleaved_VBO_id) {
        return;
    }

    if (0 == triangle_indices_VBO_id && 0 == quad_indices_VBO_id) {
        return;
    }

    // Render using the Vertex Buffer Objects.
    glsafe(::glBindBuffer(GL_ARRAY_BUFFER, this->vertices_and_normals_interleaved_VBO_id));
    int position_id = -1;
    int normal_id = -1;

    position_id = shader->get_attrib_location("v_position");
    if (position_id != -1) {
        glsafe(::glVertexAttribPointer(position_id, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), (const void*)(3 * sizeof(float))));
        glsafe(::glEnableVertexAttribArray(position_id));
    }
    normal_id = shader->get_attrib_location("v_normal");
    if (normal_id != -1) {
        glsafe(::glVertexAttribPointer(normal_id, 3, GL_FLOAT, GL_FALSE, 6 * sizeof(float), nullptr));
        glsafe(::glEnableVertexAttribArray(normal_id));
    }

    if (this->triangle_indices_size > 0) {
        glsafe(::glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, this->triangle_indices_VBO_id));
        glsafe(::glDrawElements(GL_TRIANGLES, GLsizei(std::min(this->triangle_indices_size, tverts_range.second - tverts_range.first)), GL_UNSIGNED_INT, (const void*)(tverts_range.first * 4)));
        glsafe(::glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0));
    }
    if (this->quad_indices_size > 0) {
        glsafe(::glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, this->quad_indices_VBO_id));
        glsafe(::glDrawElements(GL_QUADS, GLsizei(std::min(this->quad_indices_size, qverts_range.second - qverts_range.first)), GL_UNSIGNED_INT, (const void*)(qverts_range.first * 4)));
        glsafe(::glBindBuffer(GL_ELEMENT_ARRAY_BUFFER, 0));
    }

    if (position_id != -1) {
        glsafe(::glDisableVertexAttribArray(position_id));
    }
    if (normal_id != -1) {
        glsafe(::glDisableVertexAttribArray(normal_id));
    }

    glsafe(::glBindBuffer(GL_ARRAY_BUFFER, 0));
}

// 3DScene.cpp 418-447
std::array<float, 4> GLVolume::DISABLED_COLOR    = { 0.25f, 0.25f, 0.25f, 1.0f };
std::array<float, 4> GLVolume::SLA_SUPPORT_COLOR = { 0.75f, 0.75f, 0.75f, 1.0f };
std::array<float, 4> GLVolume::SLA_PAD_COLOR     = { 0.0f, 0.2f, 0.0f, 1.0f };
// BBS
std::array<float, 4> GLVolume::NEUTRAL_COLOR     = { 0.8f, 0.8f, 0.8f, 1.0f };
std::array<float, 4> GLVolume::UNPRINTABLE_COLOR = { 0.0f, 0.0f, 0.0f, 0.5f };

std::array<float, 4> GLVolume::MODEL_MIDIFIER_COL   = {1.0f, 1.0f, 0.0f, 0.6f};
std::array<float, 4> GLVolume::MODEL_NEGTIVE_COL    = {0.3f, 0.3f, 0.3f, 0.4f};
std::array<float, 4> GLVolume::SUPPORT_ENFORCER_COL = {0.3f, 0.3f, 1.0f, 0.4f};
std::array<float, 4> GLVolume::SUPPORT_BLOCKER_COL  = {1.0f, 0.3f, 0.3f, 0.4f};

std::array<float, 4> GLVolume::MODEL_HIDDEN_COL  = {0.f, 0.f, 0.f, 0.3f};

std::array<std::array<float, 4>, 5> GLVolume::MODEL_COLOR = { {
    { 1.0f, 1.0f, 0.0f, 1.f },
    { 1.0f, 0.5f, 0.5f, 1.f },
    { 0.5f, 1.0f, 0.5f, 1.f },
    { 0.5f, 0.5f, 1.0f, 1.f },
    { 1.0f, 1.0f, 0.0f, 1.f }
} };

float GLVolume::LOD_HIGH_ZOOM          = 3.5f;
float GLVolume::LOD_MIDDLE_ZOOM        = 2.8f;
float GLVolume::LOD_SMALL_ZOOM         = 1.4f;
float GLVolume::LAST_CAMERA_ZOOM_VALUE = 0.0f;
const float ZOOM_THRESHOLD                   = 0.3f;
const unsigned char LOD_UPDATE_FREQUENCY     = 20;
const Vec2i LOD_SCREEN_MIN                   = Vec2i(45, 35);
const Vec2i LOD_SCREEN_MAX                   = Vec2i(65, 55);

// 3DScene.cpp 514-650
GLVolume::GLVolume(float r, float g, float b, float a, bool create_index_data)
    : m_sla_shift_z(0.0)
    , m_sinking_contours(*this)
    // geometry_id == 0 -> invalid
    , geometry_id(std::pair<size_t, size_t>(0, 0))
    , extruder_id(0)
    , selected(false)
    , disabled(false)
    , printable(true)
    , is_active(true)
    , zoom_to_volumes(true)
    , shader_outside_printer_detection_enabled(false)
    , is_outside(false)
    , partly_inside(false)
    , hover(HS_None)
    , is_modifier(false)
    , slice_error(false)
    , is_wipe_tower(false)
    , is_extrusion_path(false)
    , force_transparent(false)
    , force_native_color(false)
    , force_neutral_color(false)
    , force_sinking_contours(false)
    , picking(false)
    , tverts_range(0, size_t(-1))
    , qverts_range(0, size_t(-1))
    , tverts_range_lod(0, size_t(-1))
    , qverts_range_lod(0, size_t(-1))
{
    color = { r, g, b, a };
    set_render_color(color);
    mmuseg_ts = 0;
    if (create_index_data)
        indexed_vertex_array = std::make_shared<GLIndexedVertexArray>();
}

void GLVolume::set_color(const std::array<float, 4>& rgba)
{
    color = rgba;
}

// BBS
float GLVolume::explosion_ratio = 1.0;
float GLVolume::last_explosion_ratio = 1.0;

void GLVolume::set_render_color(float r, float g, float b, float a)
{
    render_color = { r, g, b, a };
}

void GLVolume::set_render_color(const std::array<float, 4>& rgba)
{
    render_color = rgba;
}

void GLVolume::set_render_color()
{
    bool outside = is_outside || is_below_printbed();

    if (force_native_color || force_neutral_color) {
#ifdef ENABBLE_OUTSIDE_COLOR
        if (outside && shader_outside_printer_detection_enabled)
            set_render_color(OUTSIDE_COLOR);
        else {
#endif
            if (force_native_color)
                set_render_color(color);
            else
                set_render_color(NEUTRAL_COLOR);
#ifdef ENABLE_OUTSIDE_COLOR
        }
#endif
    }
    else {
        /* BBS
        if (hover == HS_Select)
            set_render_color(HOVER_SELECT_COLOR);
        else if (hover == HS_Deselect)
            set_render_color(HOVER_DESELECT_COLOR);
        else if (selected)
            set_render_color(outside ? SELECTED_OUTSIDE_COLOR : SELECTED_COLOR);
        else if (disabled)
        */
        if (disabled)
            set_render_color(DISABLED_COLOR);
#ifdef ENABLE_OUTSIDE_COLOR
        else if (is_outside && shader_outside_printer_detection_enabled)
            set_render_color(OUTSIDE_COLOR);
#endif
        else {
            //to make black not too hard too see
            std::array<float, 4> new_color = adjust_color_for_rendering(color);
            set_render_color(new_color);
        }
    }

    if (force_transparent) {
        if (color[3] < FullyTransparentMaterialThreshold) {
            render_color[3] = FullTransparentModdifiedToFixAlpha;
        } else {
            render_color[3] = color[3];
        }
    }

    //BBS set unprintable color
    if (!printable) {
        render_color[0] = UNPRINTABLE_COLOR[0];
        render_color[1] = UNPRINTABLE_COLOR[1];
        render_color[2] = UNPRINTABLE_COLOR[2];
        render_color[3] = UNPRINTABLE_COLOR[3];
    }

}

std::array<float, 4> color_from_model_volume(const ModelVolume& model_volume)
{
    std::array<float, 4> color = {0.0f, 0.0f, 0.0f, 1.0f};
    if (model_volume.is_negative_volume()) {
        return GLVolume::MODEL_NEGTIVE_COL;
    }
    else if (model_volume.is_modifier()) {
#if ENABLE_MODIFIERS_ALWAYS_TRANSPARENT
        return GLVolume::MODEL_MIDIFIER_COL;
#else
        color[0] = 0.2f;
        color[1] = 1.0f;
        color[2] = 0.2f;
#endif // ENABLE_MODIFIERS_ALWAYS_TRANSPARENT
    }
    else if (model_volume.is_support_blocker()) {
        return GLVolume::SUPPORT_BLOCKER_COL;
    }
    else if (model_volume.is_support_enforcer()) {
        return GLVolume::SUPPORT_ENFORCER_COL;
    }
    return color;
}

// 3DScene.cpp 652-843
bool GLVolume::simplify_mesh(const TriangleMesh &mesh, std::shared_ptr<GLIndexedVertexArray> va, LOD_LEVEL lod) const {
   return simplify_mesh(mesh.its,va,lod);
}
#define SUPER_LARGE_FACES 500000
#define LARGE_FACES 100000
bool GLVolume::simplify_mesh(const indexed_triangle_set &_its, std::shared_ptr<GLIndexedVertexArray> va, LOD_LEVEL lod) const
{
    if (_its.indices.size() == 0 || _its.vertices.size() == 0) { return false; }
    auto its = std::make_unique<indexed_triangle_set>(_its);
    auto m_state = std::make_unique<State>();
    if (lod == LOD_LEVEL::MIDDLE) {
        m_state->config.max_error = 0.5f;
        if (_its.indices.size() > SUPER_LARGE_FACES) {
            m_state->config.max_error = 0.4f;
        } else if (_its.indices.size() > LARGE_FACES) {
            m_state->config.max_error = 0.3f;
        }
    }
    if (lod == LOD_LEVEL::SMALL) {
        m_state->config.max_error = 0.1f;
        if (_its.indices.size() > SUPER_LARGE_FACES) {
            m_state->config.max_error = 0.08f;
        } else if (_its.indices.size() > LARGE_FACES) {
            m_state->config.max_error = 0.05f;
        }
    }

    //std::mutex  m_state_mutex;
    std::thread m_worker = std::thread(
        [va,this](std::unique_ptr<indexed_triangle_set> its, std::unique_ptr<State> state) {
            // Checks that the UI thread did not request cancellation, throws if so.
            std::function<void(void)> throw_on_cancel = []() {
            };
            std::function<void(int)> statusfn = [&state](int percent) {
                state->progress = percent;
            };
            // Initialize.
            uint32_t triangle_count = 0;
            float    max_error      = std::numeric_limits<float>::max();
            {
                if (state->config.use_count)
                    triangle_count = state->config.wanted_count;
                if (!state->config.use_count)
                    max_error = state->config.max_error;
                state->progress = 0;
                state->result.reset();
                state->status = State::Status::running;
            }
            int          init_face_count = its->indices.size();
            TriangleMesh origin_mesh(*its);
            try { // Start the actual calculation.
                its_quadric_edge_collapse(*its, triangle_count, &max_error, throw_on_cancel, statusfn);
            } catch (std::exception&) {
                BOOST_LOG_TRIVIAL(warning) << current_exception_message();
                state->status = State::idle;
            }
            if (state->status == State::Status::running) {
                // We were not cancelled, the result is valid.
                state->status = State::Status::idle;
                state->result = std::move(its);
            }
            if (state->result) {
                int          end_face_count = (*state->result).indices.size();
                if (init_face_count < 200 || (init_face_count < 1000 && end_face_count < init_face_count * 0.5)) {
                    return;
                }
                TriangleMesh mesh(*state->result);
                float        eps        = 1.0f;
                Vec3f        origin_min = origin_mesh.stats().min - Vec3f(eps, eps, eps);
                Vec3f        origin_max = origin_mesh.stats().max + Vec3f(eps, eps, eps);
                if (origin_min.x() < mesh.stats().min.x() && origin_min.y() < mesh.stats().min.y() && origin_min.z() < mesh.stats().min.z()&&
                    origin_max.x() > mesh.stats().max.x() && origin_max.y() > mesh.stats().max.y() && origin_max.z() > mesh.stats().max.z()) {
                    if (va && va.use_count() >= 2) {
                        va->load_mesh(mesh);
                    }
                }
                else {
                    state->status = State::cancelling;
                }
            }
        },
        std::move(its),std::move(m_state));
    if (m_worker.joinable()) {
        m_worker.detach();
    }
    return true;
}

Transform3d GLVolume::world_matrix() const
{
    Transform3d m = m_instance_transformation.get_matrix() * m_volume_transformation.get_matrix();
    Vec3d ofs2ass = m_offset_to_assembly * (GLVolume::explosion_ratio - 1.0);
    Vec3d volofs2obj = m_volume_transformation.get_offset() * (GLVolume::explosion_ratio - 1.0);

    m.translation()(2) += m_sla_shift_z;
    m.translate(ofs2ass + volofs2obj);
    return m;
}

bool GLVolume::is_left_handed() const
{
    // reference <Real-Time Rendering Fourth Edition> page 84
    // link: https://www.realtimerendering.com/
    const auto model_matrix = world_matrix().matrix();
    Eigen::Matrix3d subMatrix = model_matrix.block<3, 3>(0, 0);
    const auto det = subMatrix.determinant();
    if (det < 1e-6f) {
        return true;
    }
    return false;
}

const BoundingBoxf3& GLVolume::transformed_bounding_box() const
{
    if (!m_transformed_bounding_box.has_value() || last_explosion_ratio != explosion_ratio) {
        const BoundingBoxf3& box = bounding_box();
        assert(box.defined || box.min.x() >= box.max.x() || box.min.y() >= box.max.y() || box.min.z() >= box.max.z());
        std::optional<BoundingBoxf3>* trans_box = const_cast<std::optional<BoundingBoxf3>*>(&m_transformed_bounding_box);
        *trans_box = box.transformed(world_matrix());
        last_explosion_ratio = explosion_ratio;
    }
    return *m_transformed_bounding_box;
}

const BoundingBoxf3& GLVolume::transformed_convex_hull_bounding_box() const
{
    if (!m_transformed_convex_hull_bounding_box.has_value()) {
        std::optional<BoundingBoxf3>* trans_box = const_cast<std::optional<BoundingBoxf3>*>(&m_transformed_convex_hull_bounding_box);
        *trans_box = transformed_convex_hull_bounding_box(world_matrix());
    }
    return *m_transformed_convex_hull_bounding_box;
}

BoundingBoxf3 GLVolume::transformed_convex_hull_bounding_box(const Transform3d &trafo) const
{
	return (m_convex_hull && ! m_convex_hull->empty()) ?
		m_convex_hull->transformed_bounding_box(trafo) :
        bounding_box().transformed(trafo);
}

BoundingBoxf3 GLVolume::transformed_non_sinking_bounding_box(const Transform3d& trafo,Model& model) const
{
    if (object_idx() < model.objects.size())
        return model.objects[object_idx()]->volumes[volume_idx()]->mesh().transformed_bounding_box(trafo, 0.0);
    else
        return {};
}

const BoundingBoxf3 &GLVolume::transformed_non_sinking_bounding_box(Model &model) const
{
    if (!m_transformed_non_sinking_bounding_box.has_value()) {
        std::optional<BoundingBoxf3>* trans_box = const_cast<std::optional<BoundingBoxf3>*>(&m_transformed_non_sinking_bounding_box);
        const Transform3d& trafo = world_matrix();
        *trans_box                              = transformed_non_sinking_bounding_box(trafo, model);
    }
    return *m_transformed_non_sinking_bounding_box;
}

void GLVolume::set_range(double min_z, double max_z)
{
    this->qverts_range.first = 0;
    this->qverts_range.second = this->indexed_vertex_array->quad_indices_size;
    this->tverts_range.first = 0;
    this->tverts_range.second = this->indexed_vertex_array->triangle_indices_size;
    if (! this->print_zs.empty()) {
        // The Z layer range is specified.
        // First test whether the Z span of this object is not out of (min_z, max_z) completely.
        if (this->print_zs.front() > max_z || this->print_zs.back() < min_z) {
            this->qverts_range.second = 0;
            this->tverts_range.second = 0;
        } else {
            // Then find the lowest layer to be displayed.
            size_t i = 0;
            for (; i < this->print_zs.size() && this->print_zs[i] < min_z; ++ i);
            if (i == this->print_zs.size()) {
                // This shall not happen.
                this->qverts_range.second = 0;
                this->tverts_range.second = 0;
            } else {
                // Remember start of the layer.
                this->qverts_range.first = this->offsets[i * 2];
                this->tverts_range.first = this->offsets[i * 2 + 1];
                // Some layers are above $min_z. Which?
                for (; i < this->print_zs.size() &&  this->print_zs[i] <= max_z; ++ i);
                if (i < this->print_zs.size()) {
                    this->qverts_range.second = this->offsets[i * 2];
                    this->tverts_range.second = this->offsets[i * 2 + 1];
                }
            }
        }
    }
}

// slicer-cli: GLVolume::render (3DScene.cpp 847-1135) is the desktop's draw
// path, which reads the app's current shader (wxGetApp); it is never called
// for a picture. Defined empty because it is virtual (3DScene.hpp 594).
void GLVolume::render(const GUI::Camera &, const std::vector<std::array<float, 4>> &, Model &, bool, const std::array<float, 4> &, bool) const
{
}

// 3DScene.cpp 1138-1240
void GLVolume::simple_render(const std::shared_ptr<GLShaderProgram>& shader, ModelObjectPtrs &model_objects, std::vector<std::array<float, 4>> &extruder_colors, bool ban_light) const
{
    if (this->is_left_handed())
        glFrontFace(GL_CW);
    glsafe(::glCullFace(GL_BACK));

    bool color_volume = false;
    ModelObject* model_object = nullptr;
    ModelVolume* model_volume = nullptr;
    do {
        if (mmuseg_detached_from_model) {
            // Same as in render(): the Model no longer matches composite_id, so keep what is already
            // uploaded rather than rebuilding from a different ModelVolume.
            color_volume = !mmuseg_ivas.empty();
            break;
        }

        if ((!printable) || object_idx() >= model_objects.size())
            break;
        model_object = model_objects[object_idx()];

        if (volume_idx() >=  model_object->volumes.size())
            break;
        model_volume = model_object->volumes[volume_idx()];
        if (model_volume->mmu_segmentation_facets.empty())
            break;

        color_volume = true;
        if (model_volume->mmu_segmentation_facets.timestamp() != mmuseg_ts) {
            mmuseg_ivas.clear();
            std::vector<indexed_triangle_set> its_per_color;
            model_volume->mmu_segmentation_facets.get_facets(*model_volume, its_per_color);
            mmuseg_ivas.resize(its_per_color.size());
            for (int idx = 0; idx < its_per_color.size(); idx++) {
                mmuseg_ivas[idx].load_its_flat_shading(its_per_color[idx]);
                mmuseg_ivas[idx].finalize_geometry(true);
            }

            mmuseg_ts = model_volume->mmu_segmentation_facets.timestamp();
        }
    } while (0);

    if (color_volume && !picking) {
        for (int idx = 0; idx < mmuseg_ivas.size(); idx++) {
            GLIndexedVertexArray& iva = mmuseg_ivas[idx];
            if (iva.triangle_indices_size == 0 && iva.quad_indices_size == 0)
                continue;

            if (shader) {
                if (idx == 0) {
                    // model_volume stays null while detached from the Model, see above.
                    int extruder_id = model_volume != nullptr ? model_volume->extruder_id() : this->extruder_id;
                    if (extruder_id <= 0) { extruder_id = 1; }
                    //to make black not too hard too see
                    if (extruder_id > (int)extruder_colors.size()) { extruder_id = 1; }
                    std::array<float, 4> new_color = adjust_color_for_rendering(extruder_colors[extruder_id - 1]);
                    if (ban_light) {
                        new_color[3] = (255 - (extruder_id - 1))/255.0f;
                    }
                    shader->set_uniform("uniform_color", new_color);
                }
                else {
                    if (idx <= extruder_colors.size()) {
                        //shader->set_uniform("uniform_color", extruder_colors[idx - 1]);
                        //to make black not too hard too see
                        std::array<float, 4> new_color = adjust_color_for_rendering(extruder_colors[idx - 1]);
                        if (ban_light) {
                            new_color[3] = (255 - (idx - 1))/255.0f;
                        }
                        shader->set_uniform("uniform_color", new_color);
                    }
                    else {
                        //shader->set_uniform("uniform_color", extruder_colors[0]);
                        //to make black not too hard too see
                        std::array<float, 4> new_color = adjust_color_for_rendering(extruder_colors[0]);
                        if (ban_light) {
                            new_color[3] = (255 - 0) / 255.0f;
                        }
                        shader->set_uniform("uniform_color", new_color);
                    }
                }
            }
            iva.render(shader, this->tverts_range, this->qverts_range);
        }
    }
    else {
        this->indexed_vertex_array->render(shader, this->tverts_range, this->qverts_range);
    }

    if (this->is_left_handed())
        glFrontFace(GL_CCW);
}

void GLVolume::set_bounding_boxes_as_dirty()
{
    m_lod_update_index = LOD_UPDATE_FREQUENCY;
    m_transformed_bounding_box.reset();
    m_transformed_convex_hull_bounding_box.reset();
    m_transformed_non_sinking_bounding_box.reset();
}

bool GLVolume::is_sla_support() const { return this->composite_id.volume_id == -int(slaposSupportTree); }
bool GLVolume::is_sla_pad() const { return this->composite_id.volume_id == -int(slaposPad); }
// slicer-cli: GLVolume::is_sinking (3DScene.cpp 1242-1248) left out: it reads the app's printer preset.

// 3DScene.cpp 1250-1253
bool GLVolume::is_below_printbed() const
{
    return transformed_convex_hull_bounding_box().max.z() < 0.0;
}

// 3DScene.cpp 1328-1465
int GLVolumeCollection::load_object_volume(
    const ModelObject   *model_object,
    int                  obj_idx,
    int                  volume_idx,
    int                  instance_idx,
    const std::string   &color_by,
    bool 				 opengl_initialized,
    bool                 in_assemble_view,
    bool                 use_loaded_id,
    bool                 lod_enabled)
{
    // Guard against malformed or partially-loaded objects: the code below
    // dereferences volumes[volume_idx] and, in particular, instances[instance_idx]
    // (e.g. instance->get_transformation()). An object with no instances - or an
    // out-of-range index - would dereference a null/garbage pointer and crash.
    // Seen when opening some MakerWorld 3MFs via the object-color dialog. See #11016.
    if (model_object == nullptr
        || volume_idx < 0 || volume_idx >= (int) model_object->volumes.size()
        || instance_idx < 0 || instance_idx >= (int) model_object->instances.size())
        return -1;
    const ModelVolume   *model_volume = model_object->volumes[volume_idx];
    const int            extruder_id  = model_volume->extruder_id();
    const ModelInstance *instance 	  = model_object->instances[instance_idx];
    const TriangleMesh  &mesh 		  = model_volume->mesh();
    std::array<float, 4> color = GLVolume::MODEL_COLOR[((color_by == "volume") ? volume_idx : obj_idx) % 4];
    color[3] = model_volume->is_model_part() ? 0.7f : 0.4f;
    GLVolume* new_volume = new GLVolume(color[0], color[1], color[2], color[3], false);
    this->volumes.emplace_back(new_volume);
    GLVolume& v = *new_volume;
    v.set_origin_mesh_render_type(model_volume->get_origin_mesh_or_vertice_render());
    v.set_color(color_from_model_volume(*model_volume));
    v.name = model_volume->name;
    v.is_text_shape = model_volume->is_text();

    const TriangleMesh* mesh_ptr = model_volume->mesh_ptr();
    new_volume->ori_mesh = mesh_ptr;
    std::map<const TriangleMesh*, std::set<GLVolume*>>::iterator iter = g_mesh_volumes_map.find(mesh_ptr);
    bool need_create_mesh = true;
    if (iter != g_mesh_volumes_map.end()) {
        std::set<GLVolume*> & volume_set = iter->second;

        if (volume_set.empty()) {
            new_volume->indexed_vertex_array = std::make_shared<GLIndexedVertexArray>();
        }
        else {
            GLVolume* first_volume = *(volume_set.begin());
            new_volume->indexed_vertex_array = first_volume->indexed_vertex_array;
            new_volume->indexed_vertex_array_middle = first_volume->indexed_vertex_array_middle;
            new_volume->indexed_vertex_array_small  = first_volume->indexed_vertex_array_small;
            need_create_mesh = false;
        }
        volume_set.emplace(new_volume);
    }
    else {
        new_volume->indexed_vertex_array = std::make_shared<GLIndexedVertexArray>();

        std::set<GLVolume*> volume_set;
        volume_set.emplace(new_volume);
        g_mesh_volumes_map.emplace(mesh_ptr, std::move(volume_set));
    }
    if (need_create_mesh) {
#if ENABLE_SMOOTH_NORMALS
        v.indexed_vertex_array->load_mesh(mesh, true);
#else
        if (lod_enabled) {
            if (v.indexed_vertex_array_middle == nullptr)
            {
                v.indexed_vertex_array_middle = std::make_shared<GLIndexedVertexArray>();
            }

            v.simplify_mesh(mesh, v.indexed_vertex_array_middle, LOD_LEVEL::MIDDLE); // include finalize_geometry

            if (v.indexed_vertex_array_small == nullptr)
            {
                v.indexed_vertex_array_small = std::make_shared<GLIndexedVertexArray>();
            }
            v.simplify_mesh(mesh, v.indexed_vertex_array_small, LOD_LEVEL::SMALL);
        }

        v.indexed_vertex_array->load_mesh(mesh);
#endif // ENABLE_SMOOTH_NORMALS
        v.indexed_vertex_array->finalize_geometry(opengl_initialized);
    }
    v.composite_id = GLVolume::CompositeID(obj_idx, volume_idx, instance_idx);
    if (model_volume->is_model_part())
    {
        // GLVolume will reference a convex hull from model_volume!
        v.set_convex_hull(model_volume->get_convex_hull_shared_ptr());
        if (extruder_id != -1)
            v.extruder_id = extruder_id;
    }
    v.is_modifier = !model_volume->is_model_part();
    v.shader_outside_printer_detection_enabled = model_volume->is_model_part();
    if (in_assemble_view) {
        v.set_instance_transformation(instance->get_assemble_transformation());
        v.set_offset_to_assembly(instance->get_offset_to_assembly());
        // BBS: in the assembly view the per-volume assemble transformation contributes
        v.set_volume_transformation(model_volume->get_assemble_transformation());
    }
    else {
        v.set_instance_transformation(instance->get_transformation());
        v.set_volume_transformation(model_volume->get_transformation());
    }
    //use object's instance id
    if (use_loaded_id && (instance->loaded_id > 0))
        v.model_object_ID = instance->loaded_id;
    else
        v.model_object_ID = instance->id().id;

    return int(this->volumes.size() - 1);
}

void GLVolumeCollection::clear()
{
    for (auto* v : volumes)
    {
        release_volume(v);
        delete v;
    }
    volumes.clear();
}

void GLVolumeCollection::release_volume (GLVolume* volume)
{
    if (volume->ori_mesh) {
        std::map<const TriangleMesh*, std::set<GLVolume*>>::iterator iter = g_mesh_volumes_map.find(volume->ori_mesh);
        if (iter != g_mesh_volumes_map.end()) {
            std::set<GLVolume*> & volume_set = iter->second;

            volume_set.erase(volume);
            if (volume_set.empty())
                g_mesh_volumes_map.erase(iter);
        }
        else {
            //should not happen
        }
    }
}

} // namespace Slic3r

// GLVolume holds a GUI::GLModel (3DScene.hpp 353), which the pictures never
// fill; its destructor still has to be there.
namespace Slic3r { namespace GUI {
// GLModel.cpp 504-508
GLModel::~GLModel()
{
    reset();
    if (mesh) { delete mesh; }
}

// GLModel.cpp 845-862
void GLModel::reset()
{
    for (RenderData& data : m_render_data) {
        // release gpu memory
        if (data.ibo_id > 0) {
            glsafe(::glDeleteBuffers(1, &data.ibo_id));
            data.ibo_id = 0;
        }
        if (data.vbo_id > 0) {
            glsafe(::glDeleteBuffers(1, &data.vbo_id));
            data.vbo_id = 0;
        }
    }

    m_render_data.clear();
    m_bounding_box = BoundingBoxf3();
    m_filename = std::string();
}
} } // namespace Slic3r::GUI
