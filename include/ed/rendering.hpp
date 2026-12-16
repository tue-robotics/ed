#ifndef RENDERING_HPP
#define RENDERING_HPP

#include <cstdint>
#include <geolib/datatypes.hpp>

// Forward declarations
namespace ed { class WorldModel; }
namespace geo { class DepthCamera; }
namespace cv { class Mat; }

namespace ed
{

/**
 * @brief The ShowVolumes enum indicates which volumes to render
 */
enum class ShowVolumes : std::uint8_t
{
    NO_VOLUMES,
    MODEL_VOLUMES,
    ROOM_VOLUMES
};

/**
 * @brief renderWorldModel renders a world model on a depth image and a colored (3D) image
 * @param world_model world model to render
 * @param show_volumes configures which volumes to render
 * @param cam DepthCamera object used for rendering
 * @param cam_pose_inv inverse pose of the depth camera
 * @param depth_image depth image that will be rendered
 * @param image colored 3D image that will be rendered. N.B.: needs
 * to be of the same size as the depth image
 * @param flatten Flatten all the meshes to the groundplane (default: false)
 * @return
 */
bool renderWorldModel(const ed::WorldModel& world_model,
                      ShowVolumes show_volumes,
                      const geo::DepthCamera& cam,
                      const geo::Pose3D& cam_pose_inv,
                      cv::Mat& depth_image,
                      cv::Mat& image,
                      bool flatten = false);

} // End of namespace ed

#endif // RENDERING_HPP
