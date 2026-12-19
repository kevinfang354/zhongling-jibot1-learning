"""Recover a partially hidden, axis-aligned tabletop board from visible subgrids."""
import cv2
import numpy as np

from chessboard import Chessboard, board_size


def _intersections(gray, H, xy):
    # Checker junctions have alternating diagonals. Sample well inside each cell.
    offsets = np.float32([[-.26,-.26],[.26,-.26],[-.26,.26],[.26,.26]])
    pixels = cv2.perspectiveTransform(np.float32(xy[:,None,:]+offsets), H)
    values = cv2.remap(gray, pixels, None, cv2.INTER_LINEAR,
                       borderMode=cv2.BORDER_REPLICATE).astype(float)
    a,b,c,d = values.T
    return (np.abs(a+d-b-c)>100) & (np.abs(a-d)<46) & (np.abs(b-c)<46)


def check_board(board, image):
    """Verify outer extent too: a whole-cell shift can pass an inner-only check."""
    if not board.verify_view(image):
        return False
    w,h = board.columns,board.rows
    xy = np.indices((w+1,h+1)).reshape(2,-1).T
    valid = _intersections(cv2.cvtColor(image,cv2.COLOR_BGR2GRAY), board.grid_to_image, xy)
    mask = valid.reshape(w+1,h+1)
    for line in [mask[0,1:-1], mask[-1,1:-1], mask[1:-1,0], mask[1:-1,-1]]:
        if line.mean() >= .5:
            return False
    return True


def recover_board(image, columns, rows):
    """Find the unique integer offset of a partial grid, then refit with RANSAC."""
    board_size(columns,rows)
    gray = cv2.cvtColor(image,cv2.COLOR_BGR2GRAY)
    if min(columns,rows)<6 or not hasattr(cv2,'findChessboardCornersSBWithMeta'):
        raise ValueError('未找到完整棋盘，请移开遮挡。')
    for size in (4,5):
        ok, pts, meta = cv2.findChessboardCornersSBWithMeta(
            gray,(size,size),flags=cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_LARGER)
        if not ok or meta is None or pts.size != meta.size*2:
            continue
        obs = pts.reshape(*meta.shape,2)
        dx = obs[0,-1]-obs[0,0]
        if abs(dx[1]) > abs(dx[0]):
            obs=obs.transpose(1,0,2)
        if obs[0,-1,0]<obs[0,0,0]:
            obs=obs[:,::-1]
        if obs[-1,0,1]<obs[0,0,1]:
            obs=obs[::-1]
        ny,nx=obs.shape[:2]
        if nx>=columns or ny>=rows or min(nx,ny)<3:
            continue
        grid=np.indices((ny,nx))[::-1].reshape(2,-1).T.astype(float)
        H,_=cv2.findHomography(grid,obs.reshape(-1,2),cv2.RANSAC,1.35)
        if H is None:
            continue
        sx,sy=columns-nx,rows-ny
        xx,yy=np.meshgrid(np.arange(-sx,columns),np.arange(-sy,rows))
        xy=np.column_stack((xx.ravel(),yy.ravel()))
        hit=_intersections(gray,H,xy)
        scores=[]
        for oy in range(1,sy+1):
            for ox in range(1,sx+1):
                gx,gy=(xy+[ox,oy]).T
                inside=hit & (gx>0)&(gx<columns)&(gy>0)&(gy<rows)
                scores.append((int(inside.sum()),ox,oy,inside))
        scores.sort(key=lambda a:a[0],reverse=True)
        score,ox,oy,inside=scores[0]
        if score<.58*(columns-1)*(rows-1) or (len(scores)>1 and score-scores[1][0]<3):
            continue
        locations=xy[inside]
        seeds=cv2.perspectiveTransform(np.float32(locations[:,None,:]),H)
        height,width=gray.shape
        if not np.isfinite(seeds).all() or np.any(seeds<5) or np.any(seeds>=[width-5,height-5]):
            continue
        fine=cv2.cornerSubPix(gray,seeds,(4,4),(-1,-1),
                              (cv2.TERM_CRITERIA_EPS|cv2.TERM_CRITERIA_COUNT,20,.03))
        matrix,inliers=cv2.findHomography(locations+[ox,oy],fine,cv2.RANSAC,1.6)
        if matrix is None or inliers.mean()<.80:
            continue
        outer=cv2.perspectiveTransform(np.float32([[[0,0],[columns,0],[columns,rows],[0,rows]]]),matrix)[0]
        try:
            fit=Chessboard.from_clicks(columns,rows,[*outer,outer.mean(axis=0)],(width,height))
        except ValueError:
            continue
        if check_board(fit,image):
            return Chessboard(columns,rows,fit.vertices,fit.check_pixel),int(inliers.sum())
    raise ValueError('可见网格不足或边界不唯一。请露出棋盘四边，或手动选四角。')

