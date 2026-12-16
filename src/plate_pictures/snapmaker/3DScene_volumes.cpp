// Parts of references/SnapmakerOrca/src/slic3r/GUI/3DScene.cpp at e8f1aa0, for
// the plate pictures: the GLVolumes the official command line loads
// (GLVolumeCollection::load_object_volume, Snapmaker_Orca.cpp 5547) and draws
// (GLVolume::simple_render, called by render_thumbnail_internal). Each block
// below is the upstream text of the lines it names. Left out: the desktop's
// draw and selection code, which needs the app (wxGetApp), and
// get_extruders_colors (72-88), which reads the app's plater.
#include <GL/glew.h>

#include "slic3r/GUI/3DScene.hpp"
#include "slic3r/GUI/GLShader.hpp"
#include "slic3r/GUI/MeshUtils.hpp"
// slicer-cli: GUI_App.hpp, GUI_Colors.hpp, Plater.hpp, BitmapCache.hpp, Camera.hpp and Frustum.hpp left out (wxWidgets).

#include "libslic3r/BuildVolume.hpp"
#include "libslic3r/Geometry.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/SLAPrint.hpp"
#include "libslic3r/Utils.hpp"
#include "libslic3r/QuadricEdgeCollapse.hpp"
#include "libslic3r/Color.hpp"

#include <thread>
#include <algorithm>
#include <assert.h>
#include <boost/log/trivial.hpp>
#include <Eigen/Dense>

// 3DScene.cpp 41-69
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
    case GL_INVALID_ENUM: sErr = "Invalid Enum"; break;
    case GL_INVALID_VALUE: sErr = "Invalid Value"; break;
    // be aware that GL_INVALID_OPERATION is generated if glGetError is executed between the execution of glBegin and the corresponding
    // execution of glEnd
    case GL_INVALID_OPERATION: sErr = "Invalid Operation"; break;
    case GL_STACK_OVERFLOW: sErr = "Stack Overflow"; break;
    case GL_STACK_UNDERFLOW: sErr = "Stack Underflow"; break;
    case GL_OUT_OF_MEMORY: sErr = "Out Of Memory"; break;
    default: sErr = "Unknown"; break;
    }
    BOOST_LOG_TRIVIAL(error) << "OpenGL error in " << file_name << ":" << line << ", function " << function_name << "() : " << (int) err
                             << " - " << sErr;
    assert(false);
}
#endif // HAS_GLSAFE

// 3DScene.cpp 90-106
float FullyTransparentMaterialThreshold  = 0.1f;
float FullTransparentModdifiedToFixAlpha = 0.3f;
// Be careful changing this value because it could break thumbnail color due to rounding error!
// The color rendering on BambuLab's "send to printer" screen relies on the assumption that this color can be accurately rendered by OpenGL,
// value like 0.18f could not because in C++ (int)(0.18f * 255) == 45 however in OpenGL it renders this as 46
// which breaks the `SelectMachineDialog::record_edge_pixels_data()` function!
float FULL_BLACK_THRESHOLD = 0.2f;

Slic3r::ColorRGBA adjust_color_for_rendering(const Slic3r::ColorRGBA& colors)
{
    if (colors.a() < FullyTransparentMaterialThreshold) { // completely transparent
        return {1, 1, 1, FullTransparentModdifiedToFixAlpha};
    } else if (colors.r() < FULL_BLACK_THRESHOLD && colors.g() < FULL_BLACK_THRESHOLD && colors.b() < FULL_BLACK_THRESHOLD) { // black
        return {FULL_BLACK_THRESHOLD, FULL_BLACK_THRESHOLD, FULL_BLACK_THRESHOLD, colors.a()};
    } else
        return colors;
}

// 3DScene.cpp 108-199
namespace Slic3r {

// LOD mesh sharing map: maps TriangleMesh* -> LOD entry for that mesh.
// When multiple volumes reference the same TriangleMesh, LOD simplified models are shared.
// The entry holds an owning shared_ptr to the mesh, so the raw pointer used as
// lookup key cannot dangle or be reused by another mesh while the entry
// exists. Entries are maintained by load_object_volume()/release_volume():
// a volume registers itself on creation and is removed on deletion; the entry
// dies (releasing the mesh) with its last volume.
struct MeshLodEntry {
    std::shared_ptr<const TriangleMesh> mesh; // keeps the key mesh alive
    std::set<GLVolume*>                  volumes;
};
static std::map<const TriangleMesh*, MeshLodEntry> g_meshVolumesMap;

// LOD run-time constants
const unsigned char LOD_UPDATE_FREQUENCY = 20;
const float         ZOOM_THRESHOLD       = 0.3f;
// pixel thresholds for LOD screen-size evaluation
const Vec2i32       LOD_SCREEN_MIN        = Vec2i32(150, 110);
const Vec2i32       LOD_SCREEN_MAX       = Vec2i32(300, 200);
const int           SUPER_LARGE_FACES    = 500000;
const int           LARGE_FACES          = 100000;

//QEM face threshold
const int           INIT_FACE_LOW_COUNT  = 200;
const int           FINAL_FACE_LOW_COUNT = 1000;
const float         QEM_FACE_RATIO       = 0.5f;
const float         AABB_RANGE_EPSILON   = 1.0f;

//QEM Middle Small max error threshold
const float MIDDLE_LOD_NORMAL_FACE_MAX_ERROR      = 0.1f;
const float MIDDLE_LOD_SUPER_LARGE_FACE_MAX_ERROR = 0.08f;
const float MIDDLE_LOD_LARGE_FACE_MAX_ERROR       = 0.05f;

const float SMALL_LOD_NORMAL_FACE_MAX_ERROR      = 0.5f;
const float SMALL_LOD_SUPER_LARGE_FACE_MAX_ERROR = 0.4f;
const float SMALL_LOD_LARGE_FACE_MAX_ERROR       = 0.3f;

// Cached camera state for LOD evaluation
float                 GLVolume::s_lastCameraZoomValue = 0.0f;
float                 GLVolume::s_curZoom             = 1.0f;
Matrix4d              GLVolume::s_curViewProjMatrix   = Matrix4d::Identity();
std::array<int, 4>    GLVolume::s_curViewport         = {0, 0, 0, 0};

// Project a 3D point to 2D screen coordinates using the view-projection matrix
static Vec2f CalcPtInScreen(const Vec3d& pt, const Matrix4d& viewProjMat, int windowWidth, int windowHeight)
{
    Vec4d point(pt.x(), pt.y(), pt.z(), 1.0);
    Vec4d pointNDCSpace = viewProjMat * point;
    Vec3d pointScreenSpace = Vec3d(pointNDCSpace.x(), pointNDCSpace.y(), pointNDCSpace.z()) / pointNDCSpace.w();
    float x = 0.5f * (1 + pointScreenSpace(0)) * windowWidth;
    float y = 0.5f * (1 - pointScreenSpace(1)) * windowHeight;
    return Vec2f(x, y);
}

// Determine which LOD level to use based on the volume's bounding box screen-space size
static LODLevel CalcVolumeBoxInScreenBiggerThanThreshold(const BoundingBoxf3& worldAABB, const Matrix4d& viewProjMat, int windowWidth, int windowHeight)
{
    const Vec3d& min3d = worldAABB.min;
    const Vec3d& max3d = worldAABB.max;
    std::array<Vec3d, 8> srcVertices;
    srcVertices[0] = min3d;
    srcVertices[1] = Vec3d(max3d.x(), min3d.y(), min3d.z());
    srcVertices[2] = Vec3d(max3d.x(), max3d.y(), min3d.z());
    srcVertices[3] = Vec3d(min3d.x(), max3d.y(), min3d.z());
    srcVertices[4] = Vec3d(min3d.x(), min3d.y(), max3d.z());
    srcVertices[5] = Vec3d(max3d.x(), min3d.y(), max3d.z());
    srcVertices[6] = max3d;
    srcVertices[7] = Vec3d(min3d.x(), max3d.y(), max3d.z());

    BoundingBoxf box2d;
    for (int i = 0; i < srcVertices.size(); i++) 
    {
        Vec2f screenPt = CalcPtInScreen(srcVertices[i], viewProjMat, windowWidth, windowHeight);
        box2d.merge(screenPt.cast<double>());
    }
    double sizeX = box2d.size().x();
    double sizeY = box2d.size().y();
    if (sizeX >= LOD_SCREEN_MAX.x() || sizeY >= LOD_SCREEN_MAX.y()) 
    {
        return LODLevel::High;
    }
    if (sizeX <= LOD_SCREEN_MIN.x() && sizeY <= LOD_SCREEN_MIN.y()) 
    {
        return LODLevel::Small;
    } 
    else 
    {
        return LODLevel::Middle;
    }
}

// 3DScene.cpp 256-271
ColorRGBA GLVolume::DISABLED_COLOR    = ColorRGBA::DARK_GRAY();
ColorRGBA GLVolume::SLA_SUPPORT_COLOR = ColorRGBA::LIGHT_GRAY();
ColorRGBA GLVolume::SLA_PAD_COLOR     = {0.0f, 0.2f, 0.0f, 1.0f};
// BBS
ColorRGBA GLVolume::NEUTRAL_COLOR     = {0.8f, 0.8f, 0.8f, 1.0f};
ColorRGBA GLVolume::UNPRINTABLE_COLOR = {0.0f, 0.0f, 0.0f, 0.5f};

ColorRGBA GLVolume::MODEL_MIDIFIER_COL   = {1.0f, 1.0f, 0.0f, 0.6f};
ColorRGBA GLVolume::MODEL_NEGTIVE_COL    = {0.3f, 0.3f, 0.3f, 0.4f};
ColorRGBA GLVolume::SUPPORT_ENFORCER_COL = {0.3f, 0.3f, 1.0f, 0.4f};
ColorRGBA GLVolume::SUPPORT_BLOCKER_COL  = {1.0f, 0.3f, 0.3f, 0.4f};

ColorRGBA GLVolume::MODEL_HIDDEN_COL = {0.f, 0.f, 0.f, 0.3f};

std::array<ColorRGBA, 5> GLVolume::MODEL_COLOR = {
    {{1.0f, 1.0f, 0.0f, 1.f}, {1.0f, 0.5f, 0.5f, 1.f}, {0.5f, 1.0f, 0.5f, 1.f}, {0.5f, 0.5f, 1.0f, 1.f}, {1.0f, 1.0f, 0.0f, 1.f}}};

// 3DScene.cpp 295-325
GLVolume::GLVolume(float r, float g, float b, float a)
    : m_sla_shift_z(0.0)
    , m_sinking_contours(*this)
    // geometry_id == 0 -> invalid
    , geometry_id(std::pair<size_t, size_t>(0, 0))
    , extruder_id(0)
    , selected(false)
    , disabled(false)
    , printable(true)
    , visible(true)
    , is_active(true)
    , zoom_to_volumes(true)
    , shader_outside_printer_detection_enabled(false)
    , is_outside(false)
    , partly_inside(false)
    , hover(HS_None)
    , is_modifier(false)
    , is_wipe_tower(false)
    , is_extrusion_path(false)
    , force_transparent(false)
    , force_native_color(false)
    , force_neutral_color(false)
    , force_sinking_contours(false)
    , picking(false)
    , tverts_range(0, size_t(-1))
    , m_tvertsRangeLod(0, size_t(-1))
{
    color = {r, g, b, a};
    set_render_color(color);
    mmuseg_ts = 0;
}

// 3DScene.cpp 327-388
// BBS
float GLVolume::explosion_ratio      = 1.0;
float GLVolume::last_explosion_ratio = 1.0;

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
    } else {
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
            // to make black not too hard too see
            ColorRGBA new_color = adjust_color_for_rendering(color);
            set_render_color(new_color);
        }
    }

    if (force_transparent) {
        if (color.a() < FullyTransparentMaterialThreshold) {
            render_color.a(FullTransparentModdifiedToFixAlpha);
        } else {
            render_color.a(color.a());
        }
    }

    // BBS set unprintable color
    if (!printable) {
        render_color = UNPRINTABLE_COLOR;
    }

    // BBS set invisible color
    if (!visible) {
        render_color = MODEL_HIDDEN_COL;
    }
}

// 3DScene.cpp 390-584
ColorRGBA color_from_model_volume(const ModelVolume& model_volume)
{
    ColorRGBA color;
    if (model_volume.is_negative_volume())
        return GLVolume::MODEL_NEGTIVE_COL;
    else if (model_volume.is_modifier())
#if ENABLE_MODIFIERS_ALWAYS_TRANSPARENT
        return GLVolume::MODEL_MIDIFIER_COL;
#else
        color = {0.2f, 1.0f, 0.2f, 1.0f};
#endif // ENABLE_MODIFIERS_ALWAYS_TRANSPARENT
    else if (model_volume.is_support_blocker())
        return GLVolume::SUPPORT_BLOCKER_COL;
    else if (model_volume.is_support_enforcer())
        return GLVolume::SUPPORT_ENFORCER_COL;
    return color;
}

bool GLVolume::SimplifyMesh(const TriangleMesh& mesh, std::shared_ptr<GUI::GLModel> model, std::shared_ptr<std::atomic<bool>> readyFlag, LODLevel lod) const
{
    return SimplifyMesh(mesh.its, model, readyFlag, lod);
}

bool GLVolume::SimplifyMesh(const indexed_triangle_set& its, std::shared_ptr<GUI::GLModel> model, std::shared_ptr<std::atomic<bool>> readyFlag, LODLevel lod) const
{
    if (its.indices.size() == 0 || its.vertices.size() == 0) 
    { 
        return false; 
    }

    auto itsCopy = std::make_unique<indexed_triangle_set>(its);

    float maxError = std::numeric_limits<float>::max();
    if (lod == LODLevel::Middle) 
    {
        maxError = MIDDLE_LOD_NORMAL_FACE_MAX_ERROR;
        if (its.indices.size() > SUPER_LARGE_FACES) 
        { 
            maxError = MIDDLE_LOD_SUPER_LARGE_FACE_MAX_ERROR; 
        }
        else if(its.indices.size() > LARGE_FACES)    
        { 
            maxError = MIDDLE_LOD_LARGE_FACE_MAX_ERROR; 
        }
    }
    if (lod == LODLevel::Small) 
    {
        maxError = SMALL_LOD_NORMAL_FACE_MAX_ERROR;
        if (its.indices.size() > SUPER_LARGE_FACES) 
        { 
            maxError = SMALL_LOD_SUPER_LARGE_FACE_MAX_ERROR; 
        }
        else if(its.indices.size() > LARGE_FACES)    
        { 
            maxError = SMALL_LOD_LARGE_FACE_MAX_ERROR; 
        }
    }

    TriangleMesh originMesh(*itsCopy);

    // Run simplification in background thread (async, detached)
    // Ref: https://people.eecs.berkeley.edu/~jrs/meshpapers/GarlandHeckbert2.pdf
    std::thread worker = std::thread(
        [model, readyFlag, maxError, originMesh](std::unique_ptr<indexed_triangle_set> itsPtr) {
            int      initFaceCount  = itsPtr->indices.size();
            uint32_t triangleCount  = 0;
            float    maxErrCopy     = maxError;

            its_quadric_edge_collapse(*itsPtr, triangleCount, &maxErrCopy);

            // Validate simplification quality
            int endFaceCount = (*itsPtr).indices.size();
            if (initFaceCount < INIT_FACE_LOW_COUNT || (initFaceCount < FINAL_FACE_LOW_COUNT && endFaceCount < initFaceCount * QEM_FACE_RATIO)) 
            {
                BOOST_LOG_TRIVIAL(info) << "LOD simplify: rejected (too few faces) init=" << initFaceCount << " end=" << endFaceCount;
                return;
            }

            TriangleMesh simplifiedMesh(*itsPtr);
            Vec3f        originMin  = originMesh.stats().min - Vec3f(AABB_RANGE_EPSILON, AABB_RANGE_EPSILON, AABB_RANGE_EPSILON);
            Vec3f        originMax  = originMesh.stats().max + Vec3f(AABB_RANGE_EPSILON, AABB_RANGE_EPSILON, AABB_RANGE_EPSILON);

            // Ensure simplified mesh stays within original bounding box
            if (originMin.x() < simplifiedMesh.stats().min.x() &&
                originMin.y() < simplifiedMesh.stats().min.y() &&
                originMin.z() < simplifiedMesh.stats().min.z() &&
                originMax.x() > simplifiedMesh.stats().max.x() &&
                originMax.y() > simplifiedMesh.stats().max.y() &&
                originMax.z() > simplifiedMesh.stats().max.z()) {
                if (model && model.use_count() >= 2) {
                    // The model is render-disabled until the main thread sees
                    // readyFlag (GLModel.hpp threading contract), so this
                    // write is exclusive to this thread.
                    model->init_from(simplifiedMesh);
                    BOOST_LOG_TRIVIAL(info) << "LOD simplify: completed successfully, faces=" << initFaceCount
                                            << " -> " << endFaceCount
                                            << " (use_count=" << model.use_count() << ")";
                } else {
                    BOOST_LOG_TRIVIAL(info) << "LOD simplify: skipped init (use_count="
                                                << (model ? model.use_count() : 0) << ")";
                }
            } else {
                BOOST_LOG_TRIVIAL(info) << "LOD simplify: rejected (out of AABB bounds)";
            }

            // Last touch of the model: hand it over to the main thread. The
            // release store pairs with the acquire load in
            // promote_ready_lod_models(), making the init_from() writes above
            // visible before enable_render() is called.
            if (readyFlag)
                readyFlag->store(true, std::memory_order_release);
        },
        std::move(itsCopy));

    if (worker.joinable()) 
    {
        worker.detach();
    }
    return true;
}

void GLVolume::set_bounding_boxes_as_dirty()
{
    // Force immediate LOD re-evaluation
    m_lodUpdateIndex      = LOD_UPDATE_FREQUENCY;
    m_transformed_bounding_box.reset();
    m_transformed_convex_hull_bounding_box.reset();
    m_transformed_non_sinking_bounding_box.reset();
}

bool GLVolume::promote_ready_lod_models()
{
    // The LOD models stay render-disabled while their background thread may
    // still be writing them. Once the worker signals completion (release
    // store in SimplifyMesh), the acquire load below makes its writes
    // visible, and enable_render() hands the model over to the main thread.
    bool activeModelChanged = false;
    if (m_modelMiddle && m_lodMiddleReady && m_modelMiddle->is_render_disabled() &&
        m_lodMiddleReady->load(std::memory_order_acquire))
    {
        m_modelMiddle->enable_render();
        activeModelChanged = m_curLodLevel == LODLevel::Middle;
    }
    if (m_modelSmall && m_lodSmallReady && m_modelSmall->is_render_disabled() &&
        m_lodSmallReady->load(std::memory_order_acquire))
    {
        m_modelSmall->enable_render();
        activeModelChanged |= m_curLodLevel == LODLevel::Small;
    }
    return activeModelChanged;
}

Transform3d GLVolume::world_matrix() const
{
    Transform3d m          = m_instance_transformation.get_matrix() * m_volume_transformation.get_matrix();
    Vec3d       ofs2ass    = m_offset_to_assembly * (GLVolume::explosion_ratio - 1.0);
    Vec3d       volofs2obj = m_volume_transformation.get_offset() * (GLVolume::explosion_ratio - 1.0);

    m.translation()(2) += m_sla_shift_z;
    m.translate(ofs2ass + volofs2obj);
    return m;
}

bool GLVolume::is_left_handed() const
{
    const Vec3d& m1 = m_instance_transformation.get_mirror();
    const Vec3d& m2 = m_volume_transformation.get_mirror();
    return m1.x() * m1.y() * m1.z() * m2.x() * m2.y() * m2.z() < 0.;
}

const BoundingBoxf3& GLVolume::transformed_bounding_box() const
{
    if (!m_transformed_bounding_box.has_value() || last_explosion_ratio != explosion_ratio) {
        const BoundingBoxf3& box = bounding_box();
        assert(box.defined || box.min.x() >= box.max.x() || box.min.y() >= box.max.y() || box.min.z() >= box.max.z());
        std::optional<BoundingBoxf3>* trans_box = const_cast<std::optional<BoundingBoxf3>*>(&m_transformed_bounding_box);
        *trans_box                              = box.transformed(world_matrix());
        last_explosion_ratio                    = explosion_ratio;
    }
    return *m_transformed_bounding_box;
}

const BoundingBoxf3& GLVolume::transformed_convex_hull_bounding_box() const
{
    if (!m_transformed_convex_hull_bounding_box.has_value()) {
        std::optional<BoundingBoxf3>* trans_box = const_cast<std::optional<BoundingBoxf3>*>(&m_transformed_convex_hull_bounding_box);
        *trans_box                              = transformed_convex_hull_bounding_box(world_matrix());
    }
    return *m_transformed_convex_hull_bounding_box;
}

BoundingBoxf3 GLVolume::transformed_convex_hull_bounding_box(const Transform3d& trafo) const
{
    return (m_convex_hull && !m_convex_hull->empty()) ? m_convex_hull->transformed_bounding_box(trafo) : bounding_box().transformed(trafo);
}

// 3DScene.cpp 615-644
void GLVolume::set_range(double min_z, double max_z)
{
    this->tverts_range.first  = 0;
    this->tverts_range.second = this->model.indices_count();

    if (!this->print_zs.empty()) {
        // The Z layer range is specified.
        // First test whether the Z span of this object is not out of (min_z, max_z) completely.
        if (this->print_zs.front() > max_z || this->print_zs.back() < min_z)
            this->tverts_range.second = 0;
        else {
            // Then find the lowest layer to be displayed.
            size_t i = 0;
            for (; i < this->print_zs.size() && this->print_zs[i] < min_z; ++i)
                ;
            if (i == this->print_zs.size())
                // This shall not happen.
                this->tverts_range.second = 0;
            else {
                // Remember start of the layer.
                this->tverts_range.first = this->offsets[i];
                // Some layers are above $min_z. Which?
                for (; i < this->print_zs.size() && this->print_zs[i] <= max_z; ++i)
                    ;
                if (i < this->print_zs.size())
                    this->tverts_range.second = this->offsets[i];
            }
        }
    }
}

// slicer-cli: GLVolume::transformed_non_sinking_bounding_box (3DScene.cpp 586-613) left out: it reads the app's plater.

// slicer-cli: GLVolume::render (3DScene.cpp 646-659) is the desktop's draw path, which reads
// the app's shader and model (wxGetApp); it is never called for a picture. Defined empty
// because it is virtual (3DScene.hpp 359).
void GLVolume::render()
{
}

// 3DScene.cpp 661-818
void GLVolume::simple_render(GLShaderProgram*        shader,
                             ModelObjectPtrs&        model_objects,
                             std::vector<ColorRGBA>& extruder_colors,
                             bool                    ban_light)
{
    if (this->is_left_handed())
        glFrontFace(GL_CW);
    glsafe(::glCullFace(GL_BACK));

    bool         color_volume = false;
    ModelObject* model_object = nullptr;
    ModelVolume* model_volume = nullptr;
    do {
        if ((!printable) || object_idx() >= model_objects.size())
            break;
        model_object = model_objects[object_idx()];

        if (volume_idx() >= model_object->volumes.size())
            break;
        model_volume = model_object->volumes[volume_idx()];
        if (model_volume->mmu_segmentation_facets.empty())
            break;

        color_volume = true;
        if (model_volume->mmu_segmentation_facets.timestamp() != mmuseg_ts) {
            mmuseg_models.clear();
            std::vector<indexed_triangle_set> its_per_color;
            model_volume->mmu_segmentation_facets.get_facets(*model_volume, its_per_color);
            mmuseg_models.resize(its_per_color.size());
            for (int idx = 0; idx < its_per_color.size(); idx++) {
                // slicer-cli: a paint state no facet uses gives an empty set;
                // leave its model uninitialised (the draw loop skips those)
                // instead of hitting init_from's assert on empty geometry.
                if (its_per_color[idx].indices.empty())
                    continue;
                mmuseg_models[idx].init_from(its_per_color[idx]);
            }

            mmuseg_ts = model_volume->mmu_segmentation_facets.timestamp();
        }
    } while (0);

    // LOD evaluation is handled by GLVolumeCollection::render().
    // m_curLodLevel is already set before simple_render is called.

    if (color_volume && !picking) {
        // when force_transparent, we need to keep the alpha
        if (force_native_color && render_color.is_transparent()) {
            for (auto& extruder_color : extruder_colors)
                extruder_color.a(render_color.a());
        }

        for (int idx = 0; idx < mmuseg_models.size(); idx++) {
            GUI::GLModel& m = mmuseg_models[idx];
            if (!m.is_initialized())
                continue;

            if (shader) {
                if (idx == 0) {
                    int extruder_id = model_volume->extruder_id();
                    if (extruder_id <= 0)
                        extruder_id = 1;
                    // to make black not too hard too see
                    ColorRGBA new_color = adjust_color_for_rendering(extruder_colors[extruder_id - 1]);
                    if (ban_light) {
                        new_color[3] = (255 - (extruder_id - 1)) / 255.0f;
                    }
                    m.set_color(new_color);
                    // shader->set_uniform("uniform_color", new_color);
                } else {
                    if (idx <= extruder_colors.size()) {
                        // to make black not too hard too see
                        ColorRGBA new_color = adjust_color_for_rendering(extruder_colors[idx - 1]);
                        if (ban_light) {
                            new_color[3] = (255 - (idx - 1)) / 255.0f;
                        }
                        m.set_color(new_color);
                        // shader->set_uniform("uniform_color", new_color);
                    } else {
                        // to make black not too hard too see
                        ColorRGBA new_color = adjust_color_for_rendering(extruder_colors[0]);
                        if (ban_light) {
                            new_color[3] = (255 - 0) / 255.0f;
                        }
                        m.set_color(new_color);
                        // shader->set_uniform("uniform_color", new_color);
                    }
                }
            }
            if (tverts_range == std::make_pair<size_t, size_t>(0, -1))
                m.render();
            else
                m.render(this->tverts_range);
        }
    } else {
        // Select LOD model based on current LOD level
        static int lodRenderLogCounter = 0;
        lodRenderLogCounter++;
        {
            // DEBUG: color-code LOD levels for visual verification
            // GREEN = HIGH (original), BLUE = MIDDLE, RED = SMALL
            if (m_curLodLevel == LODLevel::Small && m_modelSmall && !m_modelSmall->is_render_disabled() && m_modelSmall->is_initialized()) {
                if (lodRenderLogCounter % 180 == 0)
                    BOOST_LOG_TRIVIAL(debug) << "LOD: SMALL '" << name << "'";
                const ColorRGBA previousColor = m_modelSmall->get_color();
                m_modelSmall->set_color(picking ? model.get_color() : render_color);
                //m_modelSmall->set_color(ColorRGBA::GREEN());
                m_modelSmall->render();
                if (picking)
                    m_modelSmall->set_color(previousColor);
            } else if (m_curLodLevel == LODLevel::Middle && m_modelMiddle && !m_modelMiddle->is_render_disabled() && m_modelMiddle->is_initialized()) {
                if (lodRenderLogCounter % 180 == 0)
                    BOOST_LOG_TRIVIAL(debug) << "LOD: MID '" << name << "'";
                const ColorRGBA previousColor = m_modelMiddle->get_color();
                m_modelMiddle->set_color(picking ? model.get_color() : render_color);
                //m_modelMiddle->set_color(ColorRGBA::BLUE());
                m_modelMiddle->render();
                if (picking)
                    m_modelMiddle->set_color(previousColor);
            } else if (picking && color_volume) {
                // Painted volume: the main pass never uploads the full mesh, so reuse its segment models.
                RenderMmuSegmentsForPicking();
            } else {
                if (lodRenderLogCounter % 180 == 0) {
                    BOOST_LOG_TRIVIAL(debug) << "LOD: HIGH fallback '" << name
                                              << "' lv=" << static_cast<int>(m_curLodLevel)
                                              << " s=" << (m_modelSmall ? (int)(!m_modelSmall->is_render_disabled() && m_modelSmall->is_initialized()) : -1)
                                              << " m=" << (m_modelMiddle ? (int)(!m_modelMiddle->is_render_disabled() && m_modelMiddle->is_initialized()) : -1);
                }
                // model.set_color() already called in render loop line 1301
                //model.set_color(ColorRGBA::RED());
                if (tverts_range == std::make_pair<size_t, size_t>(0, -1))
                    model.render();
                else
                    model.render(this->tverts_range);
            }
        }
    }
    if (this->is_left_handed())
        glFrontFace(GL_CCW);
}

void GLVolume::RenderMmuSegmentsForPicking()
{
    const ColorRGBA pickingColor = model.get_color();
    const bool fullRange = tverts_range == std::make_pair<size_t, size_t>(0, -1);
    for (GUI::GLModel& segmentModel : mmuseg_models)
    {
        if (!segmentModel.is_initialized())
            continue;

        const ColorRGBA previousColor = segmentModel.get_color();
        segmentModel.set_color(pickingColor);
        if (fullRange)
            segmentModel.render();
        else
            segmentModel.render(tverts_range);
        segmentModel.set_color(previousColor);
    }
}

bool GLVolume::is_sla_support() const { return this->composite_id.volume_id == -int(slaposSupportTree); }
bool GLVolume::is_sla_pad() const { return this->composite_id.volume_id == -int(slaposPad); }

// 3DScene.cpp 828-828
bool GLVolume::is_below_printbed() const { return transformed_convex_hull_bounding_box().max.z() < 0.0; }

// 3DScene.cpp 887-992
int GLVolumeCollection::load_object_volume(const ModelObject* model_object,
                                           int                obj_idx,
                                           int                volume_idx,
                                           int                instance_idx,
                                           const std::string& color_by,
                                           bool               opengl_initialized,
                                           bool               in_assemble_view,
                                           bool               use_loaded_id,
                                           bool               need_raycaster,
                                           bool               lodEnabled)
{
    const ModelVolume*   model_volume = model_object->volumes[volume_idx];
    const int            extruder_id  = model_volume->extruder_id();
    const ModelInstance* instance     = model_object->instances[instance_idx];
    auto                 color        = GLVolume::MODEL_COLOR[((color_by == "volume") ? volume_idx : obj_idx) % 4];
    color.a(model_volume->is_model_part() ? 0.7f : 0.4f);

    std::shared_ptr<const TriangleMesh> meshSharedPtr = model_volume->mesh_ptr();
    const TriangleMesh*                 meshPtr       = meshSharedPtr.get();
    this->volumes.emplace_back(new GLVolume(color));
    GLVolume& v = *this->volumes.back();
    v.set_color(color_from_model_volume(*model_volume));
    v.name = model_volume->name;

    // LOD mesh sharing: if another volume already loaded this mesh, reuse its LOD data
    v.m_oriMesh = meshPtr;
    auto iter = g_meshVolumesMap.find(meshPtr);
    if (iter != g_meshVolumesMap.end()) {
        MeshLodEntry& entry = iter->second;
        if (!entry.volumes.empty()) {
            GLVolume* firstVolume = *entry.volumes.begin();
            // Share LOD models via shared_ptr (ref-counted, safe GPU buffer sharing)
            v.m_modelMiddle = firstVolume->m_modelMiddle;
            v.m_modelSmall  = firstVolume->m_modelSmall;
            // Share the readiness flags together with the models: while a
            // flag is false its model may still be written by the background
            // thread and must stay render-disabled.
            v.m_lodMiddleReady = firstVolume->m_lodMiddleReady;
            v.m_lodSmallReady  = firstVolume->m_lodSmallReady;
            // Note: model (main mesh) is always created per-volume since it's a value type
            // This avoids dangling GPU buffer issues when one volume is destroyed
        }
        entry.volumes.emplace(&v);
    } else {
        MeshLodEntry entry;
        entry.mesh = meshSharedPtr; // keep the mesh (and thus the map key) alive
        entry.volumes.emplace(&v);
        g_meshVolumesMap.emplace(meshPtr, std::move(entry));
    }

    // Always init the main model (GLModel is a value type, not shared)
    const TriangleMesh& mesh = *meshPtr;
#if ENABLE_SMOOTH_NORMALS
    v.model.init_from(mesh, true);
#else
    v.model.init_from(mesh);
#endif // ENABLE_SMOOTH_NORMALS

    // Generate LOD simplified models only once (shared via shared_ptr)
    if (lodEnabled && !v.m_modelMiddle && !v.m_modelSmall) {
        BOOST_LOG_TRIVIAL(info) << "LOD: Creating simplified models for '" << v.name
                                << "' faces=" << mesh.its.indices.size();
        v.m_modelMiddle = std::make_shared<GUI::GLModel>();
        // Keep rendering disabled until the background thread finishes
        // init_from() (GLModel.hpp threading contract); the main thread
        // re-enables it in promote_ready_lod_models() once the ready flag
        // is observed.
        v.m_modelMiddle->disable_render();
        v.m_lodMiddleReady = std::make_shared<std::atomic<bool>>(false);
        v.SimplifyMesh(mesh, v.m_modelMiddle, v.m_lodMiddleReady, LODLevel::Middle);

        v.m_modelSmall = std::make_shared<GUI::GLModel>();
        v.m_modelSmall->disable_render();
        v.m_lodSmallReady = std::make_shared<std::atomic<bool>>(false);
        v.SimplifyMesh(mesh, v.m_modelSmall, v.m_lodSmallReady, LODLevel::Small);
    } else if (!lodEnabled) {
        BOOST_LOG_TRIVIAL(info) << "LOD: Disabled for '" << v.name << "'";
    }

    if (need_raycaster) {
        v.mesh_raycaster = std::make_unique<GUI::MeshRaycaster>(meshSharedPtr);
    }
    v.composite_id = GLVolume::CompositeID(obj_idx, volume_idx, instance_idx);

    if (model_volume->is_model_part()) {
        // GLVolume will reference a convex hull from model_volume!
        v.set_convex_hull(model_volume->get_convex_hull_shared_ptr());
        if (extruder_id != -1)
            v.extruder_id = extruder_id;
    }
    v.is_modifier                              = !model_volume->is_model_part();
    v.shader_outside_printer_detection_enabled = model_volume->is_model_part();
    if (in_assemble_view) {
        v.set_instance_transformation(instance->get_assemble_transformation());
        v.set_offset_to_assembly(instance->get_offset_to_assembly());
    } else
        v.set_instance_transformation(instance->get_transformation());
    v.set_volume_transformation(model_volume->get_transformation());
    // use object's instance id
    if (use_loaded_id && (instance->loaded_id > 0))
        v.model_object_ID = instance->loaded_id;
    else
        v.model_object_ID = instance->id().id;

    return int(this->volumes.size() - 1);
}

// 3DScene.cpp 1143-1156
void GLVolumeCollection::release_volume(GLVolume* volume)
{
    if (volume == nullptr || volume->m_oriMesh == nullptr)
        return;
    auto iter = g_meshVolumesMap.find(volume->m_oriMesh);
    if (iter == g_meshVolumesMap.end())
        return;
    MeshLodEntry& entry = iter->second;
    entry.volumes.erase(volume);
    if (entry.volumes.empty())
        // Last holder is gone: drop the entry together with its owning
        // reference to the mesh, so the key address can be reused safely.
        g_meshVolumesMap.erase(iter);
}
// slicer-cli: GLVolume::is_sinking (3DScene.cpp 820-826) left out: it reads the app's printer preset.

} // namespace Slic3r
