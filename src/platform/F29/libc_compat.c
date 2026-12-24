/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#include "platform.h"

size_t strnlen(const char *s, size_t max)
{
    size_t n = 0;
    while (n < max && s[n]) {
        n++;
    }
    return n;
}

char *strtok_r(char *s, const char *delim, char **save)
{
    if (!s) {
        s = *save;
    }
    if (s) {
        s += strspn(s, delim);
    }
    if (!s || !*s) {
        *save = NULL;
        return NULL;
    }
    *save = s;
    return strsep(save, delim);
}

char *strsep(char **s, const char *delim)
{
    char *token = *s;
    if (!token) {
        return NULL;
    }
    char *end = token + strcspn(token, delim);
    if (*end) {
        *end = '\0';
        *s = end + 1;
    } else {
        *s = NULL;
    }
    return token;
}
