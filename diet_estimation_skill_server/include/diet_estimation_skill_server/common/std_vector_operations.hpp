/**
 * \file std_vector_operations.hpp
 * \brief Utils math operations with std::vector<> without conversions
 *
 * @version 1.0
 * @author João Pedro Carvalho de Souza
 */

#ifndef DIET_ESTIMATION_SKILL_SERVER_COMMON_STD_VECTOR_OPERATIONS_HPP
#define DIET_ESTIMATION_SKILL_SERVER_COMMON_STD_VECTOR_OPERATIONS_HPP

// STL includes
#include <vector>
#include <algorithm>
#include <numeric>
#include <functional>
#include <cmath>

namespace diet_estimation_skill {
namespace std_vector_operations {

/**
 * @brief Normalize vector between specified minimum and maximum values (range [0,1])
 * @param _arr Vector to normalize (modified in-place)
 * @param min Minimum value for normalization
 * @param max Maximum value for normalization
 * @return true if successful, false if min equals max
 */
inline bool normalizeVector(std::vector<double> &_arr, double min, double max) {
    if(max == min)
        return false;

    std::vector<double> norm_arr;
    norm_arr.reserve(_arr.size());

    for (size_t i = 0; i < _arr.size(); ++i) {
        norm_arr.push_back((_arr[i] - min) / (max - min));
    }

    _arr.clear();
    _arr.swap(norm_arr);

    return true;
}

/**
 * @brief Normalize vector using min and max values from the vector itself (range [0,1])
 * @param _arr Vector to normalize (modified in-place)
 * @return true if successful, false otherwise
 */
inline bool normalizeVector(std::vector<double> &_arr) {
    double min = (double)*std::min_element(_arr.begin(), _arr.end());
    double max = (double)*std::max_element(_arr.begin(), _arr.end());

    return normalizeVector(_arr, min, max);
}

/**
 * @brief Multiply each element of a vector by a scalar
 * @param _arr Vector to modify (modified in-place)
 * @param multiplier Scalar value to multiply by
 */
inline void scalarMultiplicationToVector(std::vector<double> &_arr, double multiplier) {
    for (size_t i = 0; i < _arr.size(); ++i) {
        _arr[i] *= multiplier;
    }
}

/**
 * @brief Divide scalar by each element of vector
 * @param _arr Vector to modify (modified in-place)
 * @param scalar Value to divide by vector elements
 */
inline void vectorDivisionToScalar(std::vector<double> &_arr, double scalar) {
    for (size_t i = 0; i < _arr.size(); ++i) {
        _arr[i] = scalar / _arr[i];
    }
}

/**
 * @brief Sum two vectors element by element
 * @param _arr1 First vector
 * @param _arr2 Second vector
 * @param _result Output vector with the sum
 * @return true if vectors have the same size, false otherwise
 */
inline bool sumEachElementOfVector(const std::vector<double>& _arr1, const std::vector<double>& _arr2,
                           std::vector<double> &_result) {
    if(_arr1.size() != _arr2.size())
        return false;

    _result.resize(_arr1.size());
    for (size_t i = 0; i < _arr1.size(); ++i) {
        _result[i] = _arr1[i] + _arr2[i];
    }
    return true;
}

/**
 * @brief Sum two boolean vectors element by element
 * @param _arr1 First vector
 * @param _arr2 Second vector
 * @param _result Output vector with the sum
 * @return true if vectors have the same size, false otherwise
 */
inline bool sumEachElementOfVector(const std::vector<bool>& _arr1, const std::vector<bool>& _arr2,
                           std::vector<bool> &_result) {
    if(_arr1.size() != _arr2.size())
        return false;

    _result.resize(_arr1.size());
    for (size_t i = 0; i < _arr1.size(); ++i) {
        _result[i] = _arr1[i] || _arr2[i]; // Logical OR for boolean vectors
    }
    return true;
}

/**
 * @brief Add a scalar to each element of a vector
 * @param _arr Vector to modify (modified in-place)
 * @param scalar Value to add to each element
 * @return true if successful
 */
inline bool addScalarToVector(std::vector<double> &_arr, double scalar) {
    for (auto& element : _arr) {
        element += scalar;
    }
    return true;
}

/**
 * @brief Divide each element of a vector by a scalar
 * @param _arr Vector to modify (modified in-place)
 * @param scalar Value to divide each element by
 * @return true if successful
 */
inline bool scalarDivisionToVector(std::vector<double> &_arr, double scalar) {
    for (auto& element : _arr) {
        element /= scalar;
    }
    return true;
}

/**
 * @brief Invert each element of a vector (1/x)
 * @param _arr Vector to modify (modified in-place)
 * @return true if successful
 */
inline bool invertEachElement(std::vector<double> &_arr) {
    for (size_t i = 0; i < _arr.size(); ++i) {
        _arr.at(i) == 0 ? _arr.at(i) = NAN : _arr.at(i) = 1/_arr.at(i);
    }
    return true;
}

/**
 * @brief Get the maximum value in a vector
 * @param _arr Input vector
 * @return Maximum value
 */
inline double getMaximumValue(const std::vector<double>& _arr) {
    return (double)*std::max_element(_arr.begin(), _arr.end());
}

/**
 * @brief Get the minimum value in a vector
 * @param _arr Input vector
 * @return Minimum value
 */
inline double getMinimumValue(const std::vector<double>& _arr) {
    return (double)*std::min_element(_arr.begin(), _arr.end());
}

/**
 * @brief Calculate the sum of all elements in a vector
 * @param _arr Input vector
 * @return Sum of all elements
 */
inline double sumAllElements(const std::vector<double>& _arr) {
    return std::accumulate(_arr.begin(), _arr.end(), 0.0);
}

/**
 * @brief Calculate the average value of a vector
 * @param _arr Input vector
 * @return Average value
 */
inline double getAverageValue(const std::vector<double>& _arr) {
    double sum = sumAllElements(_arr);
    return sum / _arr.size();
}

/**
 * @brief Calculate the standard deviation of a vector
 * @param _arr Input vector
 * @return Standard deviation value
 */
inline double getStdDeviationValue(const std::vector<double>& _arr) {
    double mean = getAverageValue(_arr);

    double sq_sum = 0.0;
    for (const auto& value : _arr) {
        double diff = value - mean;
        sq_sum += diff * diff;
    }

    return std::sqrt(sq_sum / _arr.size());
}

} /* namespace std_vector_operations */
} /* namespace diet_estimation_skill */

#endif /* DIET_ESTIMATION_SKILL_SERVER_COMMON_STD_VECTOR_OPERATIONS_HPP */