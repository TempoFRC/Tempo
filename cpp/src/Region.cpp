#include "tempo/Region.h"
#include "tempo/Facade.h"

namespace tempo {

Region Region::zone(const Zone& zone) {
    const auto bounds = Tempo::pack().element_bounds(zone.id);
    if (!bounds) {
        throw std::runtime_error("tempo: no field element named '" + zone.id + "' in the game pack");
    }
    return rectangle((*bounds)[0], (*bounds)[1], (*bounds)[2], (*bounds)[3]);
}

} // namespace tempo
