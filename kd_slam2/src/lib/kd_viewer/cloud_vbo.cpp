#include "cloud_vbo.h"
#include <iostream>
#include <algorithm>
#include "cloud_vbo_frag.h"
#include "cloud_vbo_vert.h"
#include "cloud_vbo_normal_vert.h"
#include "line_segments_vbo_frag.h"

namespace kd_slam {
  using namespace std;
  
  ShaderProgramPtr PointNormal3fKDCloudVBO::_my_program;
  ShaderProgramPtr PointNormal3fKDCloudVBO::NormalsVBO::_my_program;

  ShaderProgramPtr PointNormal3fKDCloudVBO::getShaderProgram() {
    if (!_my_program) {
      ShaderPtr vertex_shader(new Shader(cloud_vbo_vert, cloud_vbo_vert_len, GL_VERTEX_SHADER));
      ShaderPtr fragment_shader(new Shader(cloud_vbo_frag, cloud_vbo_frag_len, GL_FRAGMENT_SHADER));
      _my_program.reset(new ShaderProgram(vertex_shader, fragment_shader));
      if (vertex_shader->_shader_id==0)
        throw std::runtime_error("no vertex shader loaded");
      if (fragment_shader->_shader_id==0)
        throw std::runtime_error("no fragment shader loaded");
      if (_my_program->_program_id == 0)
        throw std::runtime_error("no GL program compiled");
    }
    return _my_program;
  }

  ShaderProgramPtr PointNormal3fKDCloudVBO::NormalsVBO::getShaderProgram() {
    if (!_my_program) {
      ShaderPtr vertex_shader(new Shader(cloud_vbo_normal_vert, cloud_vbo_normal_vert_len, GL_VERTEX_SHADER));
      ShaderPtr fragment_shader(new Shader(line_segments_vbo_frag, line_segments_vbo_frag_len, GL_FRAGMENT_SHADER));
      _my_program.reset(new ShaderProgram(vertex_shader, fragment_shader));
      if (vertex_shader->_shader_id==0)
        throw std::runtime_error("no vertex shader loaded");
      if (fragment_shader->_shader_id==0)
        throw std::runtime_error("no fragment shader loaded");
      if (_my_program->_program_id == 0)
        throw std::runtime_error("no GL program compiled");
    }
    return _my_program;
  }
  
  PointNormal3fKDCloudVBO::NormalsVBO::NormalsVBO()
    :VBOBase(PointNormal3fKDCloudVBO::NormalsVBO::getShaderProgram()) {
    _color_location = glGetUniformLocation(_shader_program->_program_id, "input_color");
  }
  
  PointNormal3fKDCloudVBO::PointNormal3fKDCloudVBO(const std::vector<PointType>& cloud_)
    :VBOBase(PointNormal3fKDCloudVBO::getShaderProgram())
  {
    _color_location = glGetUniformLocation(_shader_program->_program_id, "input_color");
    point_color=Eigen::Vector3f(0.5, 0.5, 0.5);
    updateBuffer(cloud_);
  }

  void PointNormal3fKDCloudVBO::updateBuffer(const std::vector<PointType>& cloud_) {
    if (cloud_.size()>_capacity) {
      if (_capacity) {
        glDeleteVertexArrays(1, &_gl_vertex_array);
        glDeleteBuffers(1, &_gl_vertex_buffer);
      }
      // copy data on GPU: one PointType (point+normal+rgba) per vertex, interleaved
      glGenVertexArrays(1, &_gl_vertex_array);
      glBindVertexArray(_gl_vertex_array);
      glGenBuffers(1, &_gl_vertex_buffer);
      glBindBuffer(GL_ARRAY_BUFFER, _gl_vertex_buffer);
      glBufferData(GL_ARRAY_BUFFER,
                   sizeof(PointType) * cloud_.size(),
                   cloud_.empty() ? nullptr : &(cloud_[0]),
                   GL_STATIC_DRAW);
      // specify data layout
      glBindVertexArray(_gl_vertex_array);
      glVertexAttribPointer(0,
                            3,
                            GL_FLOAT,
                            GL_FALSE,
                            sizeof(PointType),
                            (const void*)offsetof(PointType, point));

      glVertexAttribPointer(1,
                            3,
                            GL_FLOAT,
                            GL_FALSE,
                            sizeof(PointType),
                            (const void*)offsetof(PointType, normal));

      glVertexAttribIPointer(2,
                             1,
                             GL_UNSIGNED_INT,
                             sizeof(PointType),
                             (const void*)offsetof(PointType, rgba));
      _capacity=cloud_.size();
    } else {
      // just copy the data
      glBindBuffer(GL_ARRAY_BUFFER, _gl_vertex_buffer);
      glBufferSubData(GL_ARRAY_BUFFER, 0, sizeof(PointType)*cloud_.size(), cloud_.data());
    }
    _size=cloud_.size();
    _normals_vbo.init(cloud_);
  }


  void PointNormal3fKDCloudVBO::draw(const Eigen::Matrix4f& projection,
                                   const Eigen::Matrix4f& model_pose,
                                   const Eigen::Matrix4f& object_pose,
                                   const Eigen::Vector3f& light_direction) {
    callShader(projection, model_pose, object_pose, light_direction);
    glUniform3fv(_color_location, 1, point_color.data());
    glBindVertexArray(_gl_vertex_array);
    glEnableVertexAttribArray(0);
    glEnableVertexAttribArray(1);
    glEnableVertexAttribArray(2);
    glDrawArrays(GL_POINTS, 0, _size / std::max(1, decimation));
    if  (show_normals) {
      _normals_vbo.normal_color=point_color;
      _normals_vbo.decimation=decimation;
    
      _normals_vbo.draw(projection,
                        model_pose,
                        object_pose,
                        light_direction);
    }
  }

  PointNormal3fKDCloudVBO::~PointNormal3fKDCloudVBO(){
    glDeleteVertexArrays(1, &_gl_vertex_array);
    glDeleteBuffers(1, &_gl_vertex_buffer);
  }


  void PointNormal3fKDCloudVBO::NormalsVBO::init(const std::vector<PointType>& cloud_, float normal_scale) {
    // own, dedicated buffer: (point, point+normal*scale) pairs, drawn as GL_LINES
    std::vector<Eigen::Vector3f> segments;
    segments.reserve(cloud_.size()*2);
    for (const auto& p : cloud_) {
      segments.push_back(p.point);
      segments.push_back(p.point + p.normal*normal_scale);
    }
    if (segments.size()>_capacity) {
      if (_capacity) {
        glDeleteVertexArrays(1, &_gl_vertex_array);
        glDeleteBuffers(1, &_gl_vertex_buffer);
      }

      glGenVertexArrays(1, &_gl_vertex_array);
      glBindVertexArray(_gl_vertex_array);
      glGenBuffers(1, &_gl_vertex_buffer);
      glBindBuffer(GL_ARRAY_BUFFER, _gl_vertex_buffer);
      glBufferData(GL_ARRAY_BUFFER,
                   sizeof(Eigen::Vector3f) * segments.size(),
                   segments.empty() ? nullptr : &(segments[0]),
                   GL_STATIC_DRAW);
      // specify data layout
      glVertexAttribPointer(0,
                            3,
                            GL_FLOAT,
                            GL_FALSE,
                            sizeof(Eigen::Vector3f),
                            (const void*)0);
      _capacity=segments.size();
    } else {
      // just copy the data
      glBindBuffer(GL_ARRAY_BUFFER, _gl_vertex_buffer);
      glBufferSubData(GL_ARRAY_BUFFER, 0, sizeof(Eigen::Vector3f)*segments.size(), segments.data());
    }
    _size=segments.size();
  }

  void PointNormal3fKDCloudVBO::NormalsVBO::draw(const Eigen::Matrix4f& projection,
                                     const Eigen::Matrix4f& model_pose,
                                     const Eigen::Matrix4f& object_pose,
                                     const Eigen::Vector3f& light_direction) {
    glLineWidth(1);
    callShader(projection, model_pose, object_pose, light_direction);
    glUniform3fv(_color_location, 1, normal_color.data());
    glBindVertexArray(_gl_vertex_array);
    glEnableVertexAttribArray(0);
    glDrawArrays(GL_LINES, 0, (_size / std::max(1, decimation)) & ~1);
  }

  PointNormal3fKDCloudVBO::NormalsVBO::~NormalsVBO(){
    glDeleteVertexArrays(1, &_gl_vertex_array);
    glDeleteBuffers(1, &_gl_vertex_buffer);
  }

} // namespace kd_slam
