#pragma once

// Loading a point cloud map that is stored in a large-coordinate frame (e.g.
// UTM, coordinates ~5e6 m) into a local frame. A float32 point cloud cannot
// hold such coordinates (float spacing at 5e6 is 0.5 m), so the shift to the
// local frame is done in double precision, from the file's own field type
// (float or double), before the points are converted to float.
//
// Datum: the origin and heading of the local frame in the file's frame,
//   p_file = Rz(yaw) * p_local + (x, y, z)  <=>  p_local = Rz(-yaw) * (p_file - (x, y, z))
// i.e. the transform file_frame -> local frame is translation (x, y, z),
// rotation yaw about z.

#include <pcl/PCLPointCloud2.h>
#include <pcl/io/pcd_io.h>
#include <pcl/io/ply_io.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include <cmath>
#include <cstdint>
#include <cstring>
#include <limits>
#include <string>

namespace ugv_nav4d_ros2
{

namespace map_cloud_datum_detail
{
inline double readField(const std::uint8_t* p, std::uint8_t type)
{
	switch(type)
	{
		case pcl::PCLPointField::FLOAT64: { double v; std::memcpy(&v, p, 8); return v; }
		case pcl::PCLPointField::FLOAT32: { float v; std::memcpy(&v, p, 4); return v; }
		case pcl::PCLPointField::INT32:   { std::int32_t v; std::memcpy(&v, p, 4); return v; }
		case pcl::PCLPointField::UINT32:  { std::uint32_t v; std::memcpy(&v, p, 4); return v; }
		case pcl::PCLPointField::INT16:   { std::int16_t v; std::memcpy(&v, p, 2); return v; }
		case pcl::PCLPointField::UINT16:  { std::uint16_t v; std::memcpy(&v, p, 2); return v; }
		case pcl::PCLPointField::INT8:    return static_cast<double>(*reinterpret_cast<const std::int8_t*>(p));
		case pcl::PCLPointField::UINT8:   return static_cast<double>(*p);
		default: return std::numeric_limits<double>::quiet_NaN();
	}
}
}  // namespace map_cloud_datum_detail

// Loads a PLY or PCD file (by extension) and expresses its points in the local
// frame of the datum (x, y, z, yaw), see above. Returns < 0 if the file could
// not be read or has no x/y/z fields. Non-finite points are kept as NaN.
inline int loadCloudWithDatum(const std::string& file, double x, double y, double z, double yaw,
                              pcl::PointCloud<pcl::PointXYZ>& out)
{
	pcl::PCLPointCloud2 blob;
	const bool pcd = file.size() > 4 && file.substr(file.size() - 4) == ".pcd";
	const int loaded = pcd ? pcl::io::loadPCDFile(file, blob) : pcl::io::loadPLYFile(file, blob);
	if(loaded < 0)
		return loaded;
	const pcl::PCLPointField* fields[3] = {nullptr, nullptr, nullptr};
	const char* names[3] = {"x", "y", "z"};
	for(const auto& f : blob.fields)
		for(int i = 0; i < 3; i++)
			if(f.name == names[i])
				fields[i] = &f;
	if(!fields[0] || !fields[1] || !fields[2])
		return -1;
	const double c = std::cos(yaw), s = std::sin(yaw);
	out.clear();
	out.width = blob.width;
	out.height = blob.height;
	out.is_dense = blob.is_dense;
	out.points.resize(static_cast<std::size_t>(blob.width) * blob.height);
	std::size_t n = 0;
	for(std::uint32_t row = 0; row < blob.height; row++)
	{
		for(std::uint32_t col = 0; col < blob.width; col++, n++)
		{
			const std::uint8_t* p = blob.data.data() + static_cast<std::size_t>(row) * blob.row_step
			                        + static_cast<std::size_t>(col) * blob.point_step;
			const double dx = map_cloud_datum_detail::readField(p + fields[0]->offset, fields[0]->datatype) - x;
			const double dy = map_cloud_datum_detail::readField(p + fields[1]->offset, fields[1]->datatype) - y;
			const double dz = map_cloud_datum_detail::readField(p + fields[2]->offset, fields[2]->datatype) - z;
			out.points[n].x = static_cast<float>(c * dx + s * dy);
			out.points[n].y = static_cast<float>(-s * dx + c * dy);
			out.points[n].z = static_cast<float>(dz);
		}
	}
	return loaded;
}

}  // namespace ugv_nav4d_ros2
