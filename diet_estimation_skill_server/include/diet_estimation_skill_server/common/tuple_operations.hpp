/**
 * \file tuple_operations.hpp
 * \brief Some operations with std::tuple<>
 *
 * @version 1.0
 * @author João Pedro Carvalho de Souza
 */

#ifndef DIET_ESTIMATION_SKILL_TUPLE_OPERATIONS_HPP
#define DIET_ESTIMATION_SKILL_TUPLE_OPERATIONS_HPP

#pragma once

#include <tuple>

namespace diet_estimation_skill {
namespace tuple_operations {

/**
 * @brief Sort tuples by second element in ascending order
 * @tparam T Tuple type
 * @param _a First tuple
 * @param _b Second tuple
 * @return true if _a's second element is less than _b's second element
 */
template <class T>
inline bool sortBySecondAscending(const T& _a, const T& _b) {
    return (std::get<1>(_a) < std::get<1>(_b));
}

/**
 * @brief Sort tuples by third element in ascending order
 * @tparam T Tuple type
 * @param _a First tuple
 * @param _b Second tuple
 * @return true if _a's third element is less than _b's third element
 */
template <class T>
inline bool sortByThirdAscending(const T& _a, const T& _b) {
    return (std::get<2>(_a) < std::get<2>(_b));
}

/**
 * @brief Sort tuples by fourth element in ascending order
 * @tparam T Tuple type
 * @param _a First tuple
 * @param _b Second tuple
 * @return true if _a's fourth element is less than _b's fourth element
 */
template <class T>
inline bool sortByFourthAscending(const T& _a, const T& _b) {
    return (std::get<3>(_a) < std::get<3>(_b));
}

/**
 * @brief Sort tuples by fifth element in ascending order
 * @tparam T Tuple type
 * @param _a First tuple
 * @param _b Second tuple
 * @return true if _a's fifth element is less than _b's fifth element
 */
template <class T>
inline bool sortByFifthAscending(const T& _a, const T& _b) {
    return (std::get<4>(_a) < std::get<4>(_b));
}

/**
 * @brief Sort tuples by sixth element in ascending order
 * @tparam T Tuple type
 * @param _a First tuple
 * @param _b Second tuple
 * @return true if _a's sixth element is less than _b's sixth element
 */
template <class T>
inline bool sortBySixthAscending(const T& _a, const T& _b) {
    return (std::get<5>(_a) < std::get<5>(_b));
}

/**
 * @brief Sort tuples by seventh element in ascending order
 * @tparam T Tuple type
 * @param _a First tuple
 * @param _b Second tuple
 * @return true if _a's seventh element is less than _b's seventh element
 */
template <class T>
inline bool sortBySeventhAscending(const T& _a, const T& _b) {
    return (std::get<6>(_a) < std::get<6>(_b));
}

/**
 * @brief Sort tuples by second element in descending order
 * @tparam T Tuple type
 * @param _a First tuple
 * @param _b Second tuple
 * @return true if _a's second element is greater than _b's second element
 */
template <class T>
inline bool sortBySecondDescending(const T& _a, const T& _b) {
    return (std::get<1>(_a) > std::get<1>(_b));
}

/**
 * @brief Sort tuples by third element in descending order
 * @tparam T Tuple type
 * @param _a First tuple
 * @param _b Second tuple
 * @return true if _a's third element is greater than _b's third element
 */
template <class T>
inline bool sortByThirdDescending(const T& _a, const T& _b) {
    return (std::get<2>(_a) > std::get<2>(_b));
}

/**
 * @brief Sort tuples by fourth element in descending order
 * @tparam T Tuple type
 * @param _a First tuple
 * @param _b Second tuple
 * @return true if _a's fourth element is greater than _b's fourth element
 */
template <class T>
inline bool sortByFourthDescending(const T& _a, const T& _b) {
    return (std::get<3>(_a) > std::get<3>(_b));
}

/**
 * @brief Sort tuples by fifth element in descending order
 * @tparam T Tuple type
 * @param _a First tuple
 * @param _b Second tuple
 * @return true if _a's fifth element is greater than _b's fifth element
 */
template <class T>
inline bool sortByFifthDescending(const T& _a, const T& _b) {
    return (std::get<4>(_a) > std::get<4>(_b));
}

/**
 * @brief Sort tuples by sixth element in descending order
 * @tparam T Tuple type
 * @param _a First tuple
 * @param _b Second tuple
 * @return true if _a's sixth element is greater than _b's sixth element
 */
template <class T>
inline bool sortBySixthDescending(const T& _a, const T& _b) {
    return (std::get<5>(_a) > std::get<5>(_b));
}

/**
 * @brief Sort tuples by seventh element in descending order
 * @tparam T Tuple type
 * @param _a First tuple
 * @param _b Second tuple
 * @return true if _a's seventh element is greater than _b's seventh element
 */
template <class T>
inline bool sortBySeventhDescending(const T& _a, const T& _b) {
    return (std::get<6>(_a) > std::get<6>(_b));
}

} /* namespace tuple_operations */
} /* namespace diet_estimation_skill */

#endif /* DIET_ESTIMATION_SKILL_TUPLE_OPERATIONS_HPP */