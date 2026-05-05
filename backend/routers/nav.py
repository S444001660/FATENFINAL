from fastapi import APIRouter, HTTPException
from schemas.navigation import NavRouteRequest, NavRouteResponse
from services.navigation import NavigationService

router = APIRouter(prefix="/api/nav", tags=["Navigation"])
nav_service = NavigationService()

@router.post("/route", response_model=NavRouteResponse)
async def get_route(request: NavRouteRequest):
    """
    Calculate the shortest path between two rooms.
    """
    result = nav_service.find_path(
        from_room_id=request.fromRoom,
        to_room_id=request.toRoom,
        accessible=request.accessible
    )
    
    if not result:
        raise HTTPException(status_code=404, detail="لم يتم العثور على مسار بين القاعتين")
        
    return result
