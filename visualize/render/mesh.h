#pragma once
#include <geometry.h>
#include <fstream>

namespace Engine
{
    using Index3i = Matrix<int, 3, 1>;

    inline std::vector<std::string> stringSplit(const std::string &strIn, char delim)
    {
        char *str = const_cast<char *>(strIn.c_str());
        std::string s;
        s.append(1, delim);
        std::vector<std::string> elems;
        char *splitted = strtok(str, s.c_str());
        while (splitted != NULL)
        {
            elems.push_back(std::string(splitted));
            splitted = strtok(NULL, s.c_str());
        }
        return elems;
    }

    struct Mesh
    {
        int nv = 0;
        int nt = 0;
        std::vector<Vector4d> vertices;
        std::vector<Vector3d> normals; // optional per-vertex normals; empty => flat face normals
        std::vector<Index3i> tInd;
        Vector3f color{1.0f, 1.0f, 1.0f};

        Mesh() = default;
        Mesh(int nv, int nt) : nv(nv), nt(nt)
        {
            vertices.reserve(nv);
            tInd.reserve(nt);
        }
        Mesh(const Mesh &) = default;
        Mesh(Mesh &&) = default;
        Mesh &operator=(const Mesh &) = default;
        Mesh &operator=(Mesh &&) = default;

        void _transform(_T t)
        {
            for (auto it = this->vertices.begin(); it != this->vertices.end(); it++)
                *it = t * (*it);
            if (!this->normals.empty())
            {
                _R r;
                Vector3d tvec;
                getRT(t, r, tvec);
                for (auto &n : this->normals)
                {
                    n = r * n;
                    norm(n);
                }
            }
        }

        void merge(const Mesh &other)
        {
            const int base_v = static_cast<int>(this->vertices.size());
            const bool had_normals = (!this->normals.empty() && this->normals.size() == this->vertices.size());
            const bool other_has_normals = (!other.normals.empty() && other.normals.size() == other.vertices.size());

            this->vertices.insert(this->vertices.end(), other.vertices.begin(), other.vertices.end());
            if (had_normals && other_has_normals)
            {
                this->normals.insert(this->normals.end(), other.normals.begin(), other.normals.end());
            }
            else if (this->vertices.size() == other.vertices.size() && other_has_normals)
            {
                this->normals = other.normals;
            }
            else
            {
                this->normals.clear();
            }

            for (const auto &tri : other.tInd)
            {
                this->tInd.emplace_back(tri[0] + base_v, tri[1] + base_v, tri[2] + base_v);
            }
            this->nv = static_cast<int>(this->vertices.size());
            this->nt = static_cast<int>(this->tInd.size());
        }

        static Mesh *load_from_file(const std::string &filename)
        {
            std::ifstream file;
            std::vector<Vector4d> vertices;
            std::vector<Index3i> tInd;
            file.open(filename, std::ios::in);
            if (file.is_open())
            {

                std::string strLine;
                while (getline(file, strLine))
                {

                    if (strLine.empty())
                        continue;
                    std::vector<std::string> splited = stringSplit(strLine, ' ');
                    if (splited[0] == "v")
                    {

                        double x = std::stod(splited[1]);
                        double y = std::stod(splited[2]);
                        double z = std::stod(splited[3]);
                        vertices.emplace_back(x, y, z, 1);
                    }
                    else if (splited[0] == "f")
                    {
                        Index3i face;
                        for (int i = 1; i < 4; ++i)
                        {
                            int index = std::stoi(stringSplit(splited[i], '/')[0]) - 1;
                            face[i - 1] = index;
                        }
                        tInd.emplace_back(face);
                    }
                    else
                    {
                        continue;
                    }
                }
                file.close();
                Mesh *mesh = new Mesh(static_cast<int>(vertices.size()), static_cast<int>(tInd.size()));
                mesh->vertices = std::move(vertices);
                mesh->tInd = std::move(tInd);
                return mesh;
            }
            else
            {
                std::cerr << "Error opening file: " << filename << std::endl;
                file.close();
                return nullptr;
            }
        }
    };

    struct cube_mesh : public Mesh
    {
        static const int cube_nv = 8;
        static const int cube_nt = 12;

        cube_mesh(const Vector3d &box) : Mesh(cube_nv, cube_nt)
        {
            double x = box[0];
            double y = box[1];
            double z = box[2];

            vertices.emplace_back(+x / 2, -y / 2, +z / 2, 1);
            vertices.emplace_back(+x / 2, -y / 2, -z / 2, 1);
            vertices.emplace_back(+x / 2, +y / 2, +z / 2, 1);
            vertices.emplace_back(+x / 2, +y / 2, -z / 2, 1);

            vertices.emplace_back(-x / 2, -y / 2, +z / 2, 1);
            vertices.emplace_back(-x / 2, -y / 2, -z / 2, 1);
            vertices.emplace_back(-x / 2, +y / 2, +z / 2, 1);
            vertices.emplace_back(-x / 2, +y / 2, -z / 2, 1);

            tInd.emplace_back(4, 2, 6);
            tInd.emplace_back(4, 0, 2);
            tInd.emplace_back(4, 1, 0);
            tInd.emplace_back(4, 5, 1);
            tInd.emplace_back(4, 7, 5);
            tInd.emplace_back(4, 6, 7);
            tInd.emplace_back(3, 1, 5);
            tInd.emplace_back(3, 5, 7);
            tInd.emplace_back(3, 7, 6);
            tInd.emplace_back(3, 6, 2);
            tInd.emplace_back(3, 2, 0);
            tInd.emplace_back(3, 0, 1);
        }
    };

    struct sphere_mesh : public Mesh
    {
        sphere_mesh(double radius, int stacks = 16, int slices = 24)
            : Mesh((stacks + 1) * (slices + 1), 2 * (stacks - 1) * slices)
        {
            normals.reserve(nv);
            const int ring = slices + 1;
            for (int i = 0; i <= stacks; ++i)
            {
                const double phi = M_PI * static_cast<double>(i) / static_cast<double>(stacks);
                const double sin_phi = std::sin(phi);
                const double cos_phi = std::cos(phi);
                for (int j = 0; j <= slices; ++j)
                {
                    const double theta = 2.0 * M_PI * static_cast<double>(j) / static_cast<double>(slices);
                    const double nx = sin_phi * std::cos(theta);
                    const double ny = sin_phi * std::sin(theta);
                    const double nz = cos_phi;
                    vertices.emplace_back(radius * nx, radius * ny, radius * nz, 1.0);
                    normals.emplace_back(nx, ny, nz);
                }
            }

            for (int i = 0; i < stacks; ++i)
            {
                for (int j = 0; j < slices; ++j)
                {
                    const int v00 = i * ring + j;
                    const int v10 = (i + 1) * ring + j;
                    const int v11 = (i + 1) * ring + (j + 1);
                    const int v01 = i * ring + (j + 1);
                    if (i != stacks - 1)
                        tInd.emplace_back(v00, v10, v11);
                    if (i != 0)
                        tInd.emplace_back(v00, v11, v01);
                }
            }
            this->nv = static_cast<int>(vertices.size());
            this->nt = static_cast<int>(tInd.size());
        }
    };
}
